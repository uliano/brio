# FMPI2C (STM32F4)

The STM32F410, F412, F413/F423 and F446 carry, beside the classic I2C of
[i2c.md](i2c.md), one instance of another design, FMPI2C1: version 2 of ST's
I2C. It is the one to reach for when the bus needs Fast-mode Plus (1 MHz), or a
rate held through a change of the core's clock. Its driver and its document are
the version's: **read [../st/i2c_v2.md](../st/i2c_v2.md) first**, for what the
silicon does, the types and verbs, the examples and every rule of calling. This
page holds what the STM32F4 decides around the block - the kernel clocks, the
interrupt lines, the DMA streams, the pads and the drive - and what was measured
on this chip.

A program includes `stm32f4/fmpi2c.hpp` and writes `FmpI2c<1>`,
`FmpI2cHost<1, pins, ...>`, `FmpI2cClient<1, pins>` and `FmpI2cPins`; the
version page's `I2cSpeed`, `I2cFlag` and `i2c_timing_for()` are `FmpI2cSpeed`,
`FmpI2cFlag` and `fmpi2c_timing_for()` here, because the plain names are the
other I2C's, and a program may use both at once. The `Request`'s fields are the
same for the two, so moving a bus from one to the other changes the host's type,
its pads, the two vectors' names, the DMA cells and the speed's type.

A bus on the Nucleo-F446RE's PC6 and PC7, on the engines (an excerpt: `P` is the
platform and `clock` the program's clock object):

```cpp
constexpr brio::FmpI2cPins pins{.scl = {'C', 6, brio::PinFunction::af4},   // FMPI2C1_SCL (DS10693 table 11)
                                .sda = {'C', 7, brio::PinFunction::af4}};  // FMPI2C1_SDA
using Bus = brio::FmpI2cHost<1, pins, brio::DmaTxEngine<1, 5, 2>, brio::DmaRxEngine<1, 2, 2>>;
using BusAo = brio::I2cBus<Bus, P, 4, brio::BusPassThrough, brio::ticks_from_ms<P>(20)>;

extern "C" void FMPI2C1_EV_IRQHandler() {
    if (Bus::isr()) { brio::post<BusAo>(brio::TransferDone{Bus::status()}); }
}
extern "C" void FMPI2C1_ER_IRQHandler() {
    if (Bus::error_isr()) { brio::post<BusAo>(brio::TransferDone{Bus::status()}); }
}
extern "C" void DMA1_Stream5_IRQHandler() {
    if (Bus::dma_isr()) { brio::post<BusAo>(brio::TransferDone{Bus::status()}); }
}
extern "C" void DMA1_Stream2_IRQHandler() {
    if (Bus::dma_isr()) { brio::post<BusAo>(brio::TransferDone{Bus::status()}); }
}

// in main(), after the clock task's init():
brio::Dma<1>::init();   // once, before the first engine of any driver on this controller
if (!Bus::init(clock, brio::FmpI2cHostConfig{.kernel = brio::FmpI2cClock::pclk})) {
    // not even 100 kHz at this kernel clock: there is no bus
}
Bus::fast_plus_drive(true);   // for a 1 MHz bus
```

## Documents of record

RM0390 Rev 6 ch. 23 (the F446's manual; the F410, F412 and F413/F423 carry the
same peripheral and their manuals have not been read), DS10693 Rev 11 table 11
for the pads and its I2C characteristics for the bus edges, RM0390 table 28 for
the DMA request mapping and ch. 9 for the DMA controller, 6.3.27 for the kernel
clock, and ES0298 Rev 8's FMPI2C items 2.12.1 to 2.12.10, whose answers are on
the version's page.

Code: `stm32f4/fmpi2c.hpp`, the family's table of facts and the names, over
`stm32f4/device_tables.hpp`. Family fixture: `test/family_stm32f4/fmpi2c.cpp`
with the units that must not compile: a second instance, the peripheral on a
part that has not got it, a bus with no SDA, one pad twice, a pad on an absent
port, an engine off the request map or on a part whose manual was not read, one
engine of two, an engine whose element is not a byte. Test suite: the version's,
`test_st_i2c_v2`, which no STM32F4 has run; against a second board,
`test_stm32f4_rubato_fmpi2c` under the preemptive kernel.

## The instance

- **One, FMPI2C1**, on APB1. ES0298 2.12.10 calls its second name a
  documentation erratum: "I2C4 and FMPI2C1 refer to the same peripheral
  instance", which is why 6.3.27 calls the selector I2C4's.
- **Two interrupt lines**, the events' and the errors' (table 142).
- **The kernel clock** is RCC_DCKCFGR2.FMPI2C1SEL's: `FmpI2cClock::pclk`, the
  default, `sysclk` or `hsi`. The first two move with the core. The HSI's 16 MHz
  refuses Fast-mode Plus, which asks 20 MHz (ES0298 2.12.2), and with APB1 at 24
  to 48 MHz it is inside the stall erratum's band (2.12.8), which the host's own
  paths do not meet.
- **No wake from Stop**: table 127 has a dash there and 23.7.1 reserves CR1's bit
  18, so `wake_from_stop()` answers false. The rest of table 127's row - 10-bit
  addressing, the three speeds, the independent clock, SMBus - is there. On the
  F410, F412 and F413/F423 the SMBus verbs answer false until their manuals are
  read.
- **Two DMA cells and no other**: FMPI2C1_TX on DMA1 stream 5 channel 2,
  FMPI2C1_RX on DMA1 stream 2 channel 2 (table 28). An engine anywhere else, or
  on a part whose manual was not read, does not compile.
- **The pads**: FMPI2C1_SCL on PC6, PD12, PD14 and PF14, FMPI2C1_SDA on PC7,
  PD13, PD15 and PF15, FMPI2C1_SMBA on PD11 and PF13, all at AF4 (DS10693 table
  11). Nothing in the code checks the alternate function.
- **The 20 mA drive** is two bits of SYSCFG_CFGR, one for SCL and one for SDA:
  whichever pad carries the signal has it ([exti.md](exti.md)).
- **The analog filter's minimum delay is taken as zero**: DS10693 states none, so
  the solver charges none.

## Bench findings

Measured on a Nucleo-F446RE at 180 MHz with 45 MHz on APB1, with this family's
own host over the same registers and the same interrupts, not with the shared
driver, which no board has run ([../st/i2c_v2.md](../st/i2c_v2.md), "The
suite"). The two pads are PC6 and PC7, wired to the same chip's I2C1 on PB8 and
PB9 with a 2.2 kOhm pull-up on each line: **the self-link**, I2C1 the target or
silent. Under "Against a partner board" the far end is an STM32G0B1RE.

**The kernel-clock multiplexer moves the whole arithmetic.** The three sources
measured 45 MHz (APB1), 180 MHz (SYSCLK) and 16 MHz (HSI), each read back from
RCC_DCKCFGR2. Fast-mode Plus is reachable on the first two and refused on the
HSI, the host answering `i2c_rejected`, ES0298 2.12.2 wanting 20 MHz for it.
ES0298 2.12.8's band lands the other way round: the HSI against a 45 MHz APB1 is
a ratio of 2.8 and sits inside the 1.5..3 window, while the APB clock (1.0) and
SYSCLK (0.25) do not; the host stalls in it neither under `interrupt` nor under
`dma` (below).

**The speed asked is a ceiling on the wire, and the rate of ST's timing utility
is not.**
SCL was counted on the clock pad's own input buffer while an address
phase ran - the pad is an open-drain alternate function, so its IDR is the
wire - and the period measured less the tSCLL + tSCLH the register
programs is the detection delay 23.4.9 calls tSYNC1 + tSYNC2, judged on
the mean gap of the probe's clocks (nothing stretches them; the shortest
gap moves with the polling loop's phase by up to a hundred core cycles).
On the 2.2 kOhm wire it came out **between about 165 and 395 ns** over
the eight rows - always above the floor the chooser
charges (22, 89 and 250 ns at 180, 45 and 16 MHz), and well under the
1000 / 750 / 500 ns tables 134 and 135 assume. The mean rate on the pad:

| kernel | speed | stated (the ceiling) | measured | tSYNC measured |
|--------|-------|----------------------|----------|----------------|
| APB1 45 MHz | Sm | 99557 Hz | 97613 Hz | 289 ns |
| APB1 45 MHz | Fm | 394736 Hz | 368098 Hz | 272 ns |
| APB1 45 MHz | Fm+ | 1000000 Hz | 845070 or 849056 Hz | 267 or 273 ns |
| SYSCLK 180 MHz | Sm | 98955 Hz | 97402 or 97455 Hz | 178 or 183 ns |
| SYSCLK 180 MHz | Fm | 396475 Hz | 375000 Hz | 167 ns |
| SYSCLK 180 MHz | Fm+ | 1000000 Hz | 865384 Hz | 178 ns |
| HSI 16 MHz | Sm | 98765 Hz | 98576 Hz | 269 ns |
| HSI 16 MHz | Fm | 400000 Hz | 378151 Hz | 394 ns |

Not one row runs above the speed asked. With each APB1 row's measured tSYNC
stated to `init()`, the same speeds give 99502, 392156 or 384615 and 1011235 Hz
on the pad (1809, 459 or 468 and 178 core cycles of mean gap), where the period
formula with that tSYNC states 1808, 456 or 460 and 180 cycles.

A word solved against the manual's budgets runs a wire with faster edges fast:
at 45 MHz, table 135's 750 ns give register low and high times of 1288 and 577
ns, and with this wire's measured 272 ns that is 468 kHz for 400, past fast
mode's ceiling (the arithmetic, not a measurement). The default is the floor for
that reason.

**ST's own arithmetic, the reference for the choice above, errs fast.** The HAL
takes a precomputed TIMINGR; ST computes it in CubeMX and in the timing
utility its STM32Cube examples ship (`I2C_GetTiming()`, the
`i2c_timing_utility.c` of STM32CubeH7's and STM32CubeU5's I2C examples,
the same function in their boards' BSP bus files). It charges each of the low
and high parts tAF(min) (50 ns, fixed in its source for every part) + tDNF + 2 x
tI2CCLK, plus a "typical" rise and fall of 640 + 20 ns (Sm), 250 + 100
(Fm) and 60 + 100 (Fm+), and keeps the candidate CLOSEST to the rate
asked inside a band of plus or minus 20 per cent - so it lands on either
side of the rate on its own model, and above it on a wire with faster
edges than it assumes. At 45 MHz it answers 0x30A03234, 0x00F02136 and
0x00400A12: on the fastest wire 107.1 kHz, 483.9 kHz and 1.32 MHz, and on
this one (its low and high parts plus the measured delays) 105.0 kHz, 444 kHz and
1.07 MHz - all three above the rate asked, the Fm one past the mode's
ceiling. The two methods share every inequality (the setup and hold
bounds, 23.4.3's conditions) and differ in that one charge.

**The other I2C of this family keeps its stated rate.** The classic I2C1
(CCR, RM0390 27.6.8), run as a host through the same probe on the same
wire and counted on PB8: 100166 Hz, once in thirteen runs 100000, against the 100000 its CCR
states, and 395604 Hz, once 392156, against 394736, within four core cycles of 456 at 180 MHz,
inside a turn of the poll. Its arithmetic is [i2c.md](i2c.md)'s; what the
comparison shows is that its period does not grow by a detection delay
the way this peripheral's does, and that with CCR rounded up its stated rate is
its ceiling too, within one turn of the polling loop.

**The idle time-out needs no peer.** TIMEOUTA with TIDLE set watches both lines
standing high, which is what an empty bus does: armed at 50 us it raised TIMEOUT
after **51.1 or 51.2 us**, the 9008 core cycles (TIMEOUTA + 1) x 4 kernel
periods make (23.4.12) and 204 more. Cleared on a bus that is still idle it came
back in another 8975 to 8990 core cycles, 50 us again: a level and not an event
on this die; the manual says nothing of a clear on an idle bus. The same code
with TIDLE clear, the SCL-low watcher, stayed quiet over the same wait: the two
modes measured apart.

**A START left standing is taken by the ICR on this die.** A program's own use of
the resource can park a START behind a data line held low. On the STM32F446RE
that START stood until the ICR write `start()` opens with cleared it (23.7.8;
ES0298 2.12.6 says the same), and the tenure then ran, thirteen runs of thirteen;
the STM32G0B1RE's stands through the same write
([../stm32g0/i2c.md](../stm32g0/i2c.md)), and there `start()` answers
`i2c_bus_error`.

**The target half answers a real controller.** As the peer of
the chip's own I2C1 on the same wires, `FmpI2cClient<1>` served from its
own two vectors is a register file at 0x2C - the address match, each
byte received and wanted, the controller's closing NACK (its byte asked
for ahead dropped by 23.7.7's TXE flush) all reported by `service()` -
through 73 verdicts of that controller's, and CR2's NACK bit set as the byte
before is taken refuses a chosen written byte (23.7.2: "a NACK is sent
after current received byte"), 192 refusals of 192 on time with the core
at 180, 48 and 16 MHz ([i2c.md](i2c.md)).

**What a tenure costs this host** (`bench_stm32f4`'s letter `i` on the same
wires, I2C1 the target served on the same core, its entries counted apart). The
SCL period measured on the pad is 488 core cycles at the 400 kHz row: 368.9 kHz,
under the ceiling as above, which carries 41.0 KB/s at nine periods a byte. At
400 kHz a one-byte write costs 1052 to 1056 cycles beyond the wire, in one
interrupt, and a register read 1+1 costs 1615, in two. A 255-byte write and read
take 1.00 times the wire's time on the pump (255 interrupts, 106 cycles of
handler a byte written and 113 read) and on the engines (one interrupt): a write
at 40769 and 40759 B/s against 40805, the rate the letter computes for that
tenure with its address, START and STOP. `start()` is 340 to 345 cycles for a
write on the pump, 317 for a read, 312 for a probe and 304 for an address not
acknowledged, and the longest entry is 335 cycles of the event vector. The fixed
cost includes the target's, because the classic I2C stretches SCL from its
address match until its vector has run, on the same core: in the same image I2C1
as the host against this peripheral as the target pays 210 for the same write
([i2c.md](i2c.md)).

**Which mechanism, by the cycles** (the same letter, every row of one image, three
runs that differ by at most two cycles a row). `irq` is how many entries the two I2C
vectors and the two streams took, and `isr` the cycles inside them between the
meter's stamps, the bench's two timer reads around each entry. `start` is `start()`'s
cycles, counted because on this peripheral the engines are started there. The last
column is start + isr under `dma` less the same under `interrupt`, the entries apart.
At 400 kHz; at 100 kHz every row is within two cycles of these:

| half | `interrupt`: start, irq, isr | `dma`: start, irq, isr | `dma` - `interrupt` |
|---|---|---|---|
| write 1 | 340, 1, 236 | 399, 1, 293 | +116 |
| write 2 | 344, 2, 358 | 457, 1, 346 | +101 |
| write 3 | 344, 3, 464 | 457, 1, 346 | -5 |
| write 16 | 345, 16, 1842 | 457, 1, 346 | -1384 |
| read 1 | 317, 1, 255 | 439, 1, 309 | +176 |
| read 2 | 317, 2, 387 | 443, 1, 309 | +48 |
| read 16 | 317, 16, 1971 | 443, 1, 309 | -1536 |
| register read 1+1 | 344, 2, 445 | 451, 2, 507 | +169 |
| register read 1+2 | 344, 3, 584 | 453, 2, 507 | +32 |
| register read 1+16 | 344, 17, 2165 | 453, 2, 507 | -1549 |

The first byte's place shows in both columns: a write's `start()` pays the TXDR
flush and the store, 344 cycles against the read's 317 on the vector (340 for a write
of one, which arms no TXIE), and under
`dma` a write of two or more 457, which programs a stream too, against 399 for a
write of one, which does not. An address nobody answers takes one interrupt, 263
cycles of handler under `interrupt` and 324 under `dma`, against an answered
probe's 236 and 293.

The pump's figure a byte past the first is the slope, 106 cycles written
and 113 read, one entry each, and an entry's own exception entry and
return - about 24 cycles on the Cortex-M4 (ARM DDI 0439B 3.9.1, twelve
each way at zero wait states), which no stamp sees - comes on top for
every interrupt counted. In core cycles, then:
- **a write half costs the core fewer cycles on the engines from three bytes**:
  -5 on the stamps at three, with two interrupts fewer. At two, +101 on the stamps
  less one entry is still 77 over;
- **a read half from three**: +48 on the stamps at two, less one entry, is still 24
  over. At three the slope makes the stamps -65, before the two entries saved;
- **a register read with a one-byte index from a read of three**: +32 on the stamps at
  1+2, less one entry, is 8 over. At 1+3 the slope makes the stamps -81, before the
  two entries saved.

The table has no rows for a read of three or a 1+3, which are the slope, nor for
a two-byte index, which nothing measures here. The engines' fixed cost to the
core, their program in `start()` and their share of the entry, is about 223
cycles for a write half of two or more (457 + 346 less 344 + 236) and 180 for a
read half (443 + 309 less 317 + 255), against a byte's 110 or so on the pump.
The speed moves none of these lengths: the same rows at 100 kHz say so. The
letter has no row at 1 MHz, because its target is the classic I2C1, which stops
at 400 kHz; at 1 MHz a byte is some 1620 core cycles of wire against the pump's
entry of 130 or so.

These figures are of one image, and placement moves them. The pump's path
is the same instructions in images that differ elsewhere, but at 180 MHz the flash
has five wait states behind its accelerator, and where a handler's branches land
changes what it pays. So a
length above is good to about one byte, and a difference of a few dozen cycles
between two images is no finding. The core
sleeps while a stream works: the platform's idle is a WFI that asks no
stream anything, and Sleep keeps the DMA clocked (RM0390
6.3.15: DMA1LPEN is set at reset and written by no verb here) - so on
this family `dma` costs no sleep, only its fixed cycles.

**The receive stream at STOPF.** With no completion entry STOPF is a `dma` read's
one edge, and it says the wire is over: RXNE rose more than a period and a half
earlier, and the stream still had its peripheral port's arbitration and its memory
port's to win (9.3.5). So the entry asks SxCR.EN, one register read. EN low is on
time: a transfer is the load, the store and the count, in that order (9.3.3), and
EN falls when the count reaches zero (9.3.14). EN high is a late stream, or an
address not acknowledged that left it nothing to move; the version's page has what
the driver does then ([../st/i2c_v2.md](../st/i2c_v2.md), "The receive channel at
the STOP").

**A load makes a stream late by itself** (on the self-link, at 1 MHz against the
partner). A load, on this page, is other DMA traffic. DMA1 has no
memory-to-memory (9.3.7), so what loads this stream's controller is
peripheral-paced streams: a timer's DMA request at `very_high`, above the host's
`high`, a word from the timer's counter on APB1 to one word of SRAM, on the
streams of DMA1 the host does not hold (0, 1, 3, 4, 6 and 7, RM0390 table 28),
each every so many counts of the timers' 90 MHz. The copies, on this page, are
four memory-to-memory blocks on DMA2's streams 0, 4, 5 and 7 at `very_high`, 256
words of SRAM each, started again by the core while it waits for the reply; they
meet the stream at the memory, through the bus matrix. The host's `high` is
fixed by the host; the level of a program's own streams and copies is the
program's, and no row here runs this load at a lower one. Late is EN up at the
vector's read of SxCR. The figures are over fifteen runs on 180 MHz with 45 MHz
on APB1, and "beats" is what the paced streams moved in 100 us with the copies
idle, the bus's own figure being 2250 (45 MHz, two clocks an access):

| load | beats | late at 400 kHz, reads of 1, 2, 8 (2250 each) | late at 100 kHz (750 each) | late at 1 MHz (1500 each) |
|---|---|---|---|---|
| nothing else | 0 | 0, 0, 0 | 0, 0, 0 | 0, 0, 0 |
| six streams every 32 | 1690 | 0, 0, 0 | 0, 0, 0 | 0, 0, 0 |
| four every 17 | 2118 | 0, 0, 0 | 0, 0, 0 | 0, 0, 0 |
| three every 8 | 2111 | 0, 0, 0 | 0, 0, 0 | 0, 0, 0 |
| four copies | 0 | 0, 0, 0 | 0, 0, 0 | 0, 0, 0 |
| two every 16, and the copies | 1127 | 0, 0, 0 | 0, 0, 0 | 0, 0, 0 |
| six every 48, and the copies | 1127 | 0, 0, 0 | 0, 0, 0 | 0, 0, 0 |
| two every 8, and the copies | 1501 | 0, 0, 133 | 0, 0, 58 | 620, 1049, 1205 |
| three every 16, and the copies | 1689 | 11, 364, 1973 | 2, 278, 613 | 1499, 1477, 1495 |
| three every 12, and the copies | 1999 | 1922, 1481, 2176 | 304, 643, 733 | not run |

Two streams every 8 ask 2250 beats and move 1501, fewer than three every 8: in a
sweep outside the suite one stream and two both stopped at 1502 however fast
they were paced ([dma.md](dma.md)), and why is not established. In this table's
rows no load of paced streams alone made one late and neither did the copies
alone, and the rows that did have both; the load in the next paragraph needs no
copies. Every one of the table's 130500 reads was exact in the vector, ahead of
anything a reply could read, `i2c_ok`, with no byte left in RXDR and the stream
still once the reply stood. **So the late path is reached by itself, 88 reads of
eight in a hundred at 400 kHz under the heaviest of those rows and all but 29 of
its 4500 reads at 1 MHz, and the entry holds.** Under three streams every 16 and
the copies, a first byte refused on a write of four: `i2c_nack_data`, and the
next write of eight whole, 1500 of 1500. The entry's body, between two reads of
the cycle counter, is at most 257 cycles on an unloaded read and 2354 on a late
one, the stop's wait for its beat: 13 us in the vector. The last row has no 1
MHz column, for what such a load can do to the core: at 1 MHz one stood the core
still once, and no bound on such a load is established ([dma.md](dma.md), "Not
covered yet").

**A load past what the bus takes starves the stream outright** (fifteen runs).
Three streams every 5, asking 5400 beats in 100 us against the bus's 2250: the
stream is not served at all while the load stands. A read of one finds its byte
in RXDR with EN up, 1500 of 1500. EN then falls with no beat, and the entry's
own read puts the byte in memory, exact, and the read of eight started behind
it, with the load off, is exact, 1500 of 1500. **With the entry changed to leave
RXDMAEN up over that read of RXDR: the read of one exact, and the read of eight
behind it wrong 300 of 300 over three runs, every one `i2c_ok`, its count at
zero and its first cell not a byte on the wire.** The cost of the order is a
read-modify-write of CR1 on the late path alone: in the release listing an
on-time read takes the branch on EN low before it. A read of two or more under
this load does not end while it stands: its first byte is not taken, so SCL
stays low (23.4.7), and only the arbiter's per-bus timeout answers it; after
`recover()` the next read is whole, 45 of 45.

**The stop on the silicon.** With the vector's line off, the bench holds RXDMAEN
down, lets the DMA request up once RXNE stands and clears EN 0 to 47 turns of a
delay loop later (4 to 6 core cycles a turn), 20 stops a turn, with nothing else
moving, under a `very_high` stream on the same controller and under the copies.
The first read after EN reads low is the memory cell, then the stream's flags
and its count. Over fifteen runs, 14400 stops under each: in 14100 the stream
had the byte, and in every one of them, at that first read, the byte was in
memory, the count at zero and TCIF up, with EN read high at most once. In the
other 300 of each, one stop in 48, the clear came ahead of the DMA request and
the byte stayed in RXDR. That is what these stops landed on, at those steps and
loads; no stop was timed against the stream's two accesses (the second list
below). 9.3.13 reads the other way for data in a FIFO: its flush "continues
transferring the remaining data ... (even though stream is effectively
disabled)" and ends with TCIF. This stream is in direct mode, where a byte
passes through the FIFO and is "immediately drained" (9.3.7), and the manual
does not say which of the two covers that byte, which is why the silicon was
asked.

**The same stop on the host's own path.** A DMA request held down to the STOPF
entry and let up there, 0 to 7 turns ahead of the host's body, makes the entry
stop a running stream over a standing request. On 7200 reads of one, two and
eight at 400 kHz (fifteen runs) and 4500 at 1 MHz (fifteen runs), every one was
exact in the vector, ahead of anything a reply could read, the stream having the
byte every time. Each 400 kHz read is followed by a read of eight, 7200 whole of
7200, and at 1 MHz the partner's count judges the sequence. Over the transmit
stream, a first byte of four refused with the same stage, 2400 writes:
`i2c_nack_data`, the next write of eight whole on I2C1.

**The byte the stream is never asked for.** Taking the DMA request away for the
whole last byte, on 2250 reads of one, two and eight over fifteen runs, the
stream was running with the byte in RXDR at every STOPF entry, and every one
came out exact. With the entry changed to stop the stream and sweep RXNE, it
reads 0 exact of 150.

**A clear ahead of the DMA request leaves a stray beat, in one order.** A stray
beat is one the next DMA block's start takes with RXDMAEN clear and nothing on
the wire, its count one down. When the clear lands first, one stop in 48 above,
and RXDR is then read with RXDMAEN up, that beat comes 1500 of 1500. With
RXDMAEN taken down ahead of that read, 0 of 1500. The manual does not describe
this ([dma.md](dma.md) has it). A stream a load starves lands there on every
late read of one (above), so the entry takes RXDMAEN down at EN low, ahead of
that read.

**How near a stream comes to the wire's end.** Polled with the vector's line off
and the DMA request let up as RXNE rises: the time to EN low is the stream's
lag, and the time to STOPF the window it has. Longest lag and shortest window
over fifteen runs at each speed, in core cycles:

| load | 400 kHz: lag, window | 1 MHz: lag, window |
|---|---|---|
| nothing else | 256, 804 | 267, 407 |
| a `very_high` stream, a beat every 10 | 104, 921 | 267, 274 |
| the copies | 315, 411 | 289, 165 |

These are not a margin. The two figures of a cell come from different tenures.
The cell at 1 MHz with nothing else reads 99 and 407 over twelve runs of that
measurement alone, and 267 and 423 among others, and nothing here says what
lengthened it (the second list below). Under the copies the wait for RXNE also
starts copies between its reads, so by the code it can date RXNE late and
shorten that window. Every poll is good to a turn of three register reads,
itself not timed. The chapter states no bound on a stream's lag, and the load
table above has tenures that had a running stream at STOPF, so the entry's read
of SxCR is what a read on a stream rests on.

**The target follows a clock round, never brought up again** (on the
self-link, I2C1 the controller, ten runs). Brought up once
under the `DynamicClock` at the boot rate, the target answered its identity and kept
its scratch register at 100 and 400 kHz after a round to 48 MHz (kernel 24 MHz,
TIMINGR 0xA50F27) and one to 16 MHz (kernel 16 MHz, TIMINGR 0x620919), each the
rung's own row; CR2.NACK set by hand stood across a round back to the boot rate. With
the STOP interrupt off and a write's STOPF left unread, the target's `prepare()`
answered busy and the round answered busy with the core left at its rate; once STOPF
was read the round was done and the scratch register read back what was written.
Solved for Fast-mode Plus at the boot rate, the target answered `cannot` for 16 MHz,
the round was refused and TIMINGR (0x830E19) and the core stayed. On the HSI it was
ready with STOPF unread, and the round to 16 MHz cycled nothing: STOPF still standing
after it, TIMINGR and the kernel's 16 MHz unchanged. The controller's write ends with
its STOP requested and not yet on the wire ([i2c.md](i2c.md)), so STOPF
is read after a wait of at most 100 us.

**Against a partner board.** The partner is an STM32G0 on the same two nodes,
running `twi_peer`, the suites' scriptable target, commanded in band over the
bus under test by frames of a protocol every family shares (twi_link).

- **Fast-mode Plus with every byte acknowledged**: a write and a read of
  eight bytes at the 1 MHz row, byte-exact, the partner's target - solved
  for Fm+ - accounting 8 taken and 8 served; the write, on the pump, averages **768 to
  782 kHz** of SCL (81 periods in a stopwatch that holds the request's cost
  and the partner's polled target stretching each byte), judged never above
  the ceiling the Fm+ word makes with the floor's tSYNC (1 MHz, 23.4.9).
- **`unstick()` against a client that really holds SDA**: held by the
  partner's GPIO until four SCL falling edges (latched by its EXTI), the
  line is free at the **fourth pulse** and `unstick()` answers 4; held to
  its deadline, **0xFF**; on the freed wire, 0.
- **The arbiter's per-bus timeout over this host**: a tenure the
  partner stretches 40 ms at its address is answered `i2c_timeout` by
  `I2cBus` at its 20 ms limit, and the same host carries the command
  channel after `recover()`.
- **TIMEOUTA against a held clock**, which an idle bus cannot stage: with the
  clock-low watcher at 25 ms and the partner holding SCL 40 ms at the address,
  TIMEOUT reaches the error vector **25 ms** into the hold, every run - and the
  tenure goes on: this host sweeps the flag (no tenure here arms a time-out of
  its own), the silicon sends nothing of its own on it. This tenure is driven by
  hand, with no arbiter and no timeout over it, so when the holds are over the
  write completes `i2c_ok`, in 147 ms for two bytes: the three holds, at the
  address and on each byte, are 120 ms of that, and the rest is not broken down.
- **`commit()` derives the APB1 rate** from the new SYSCLK (`apb_hz_at`,
  [clock.md](clock.md)), never read back from the RCC: measured when the users
  were told before the RCC moved, a divider read back then was the rate being
  left. With that derivation taken out and the divider read back, a switch from
  180 to 48 MHz solves TIMINGR for 12 MHz where 24 runs and the bus goes at
  **1809 thousandths** of 100 kHz, and at 16 MHz at 1713, on a kernel clock read
  as 8 MHz. Derived, at core rates of 180, 48 and 16 MHz the bus goes at **954,
  942 and 904 thousandths**, byte-exact against the partner at each. The letter
  reads TIMINGR back against the chooser's word for each rung's APB1 and judges
  the write never faster than the ceiling that word makes with the floor's tSYNC
  (996, 1001 and 988 thousandths with the truncations, 23.4.9) nor below a
  quarter under the rate asked (the framework's window for an I2C clock,
  [overview.md](../design/overview.md)); how much slower inside it - the
  request's own cost and the partner's polled target - is printed.

**ES0298 2.12.8: no stall on the host's path, in the band or out of it.** The
band is measured at one ratio, 2.81; the rest of it rests on the arithmetic and
the erratum's clause below. The bench ran writes of 2, 16 and 255 bytes to the
partner's target with the HSI as the kernel against the 45 MHz APB1, a ratio of
2.81, under `interrupt` and under `dma`, at 100 and 400 kHz; a stall is a tenure
with no completion inside twice its wire time plus 3 ticks, recovered by
`recover()`'s PE cycle, the partner's count, sum and address matches read back
after each batch of a hundred writes (twenty of the 255). Beside them runs a
control the host does not contain, staged through the resource's verbs: TXDR
left empty, the stream started on the whole run before the START, STOPF polled -
the sequence the erratum describes. Over 15 runs:

| kernel | writes under | tenures | stalled |
|---|---|---|---|
| HSI, ratio 2.81 | `interrupt` | 6600 | 0 |
| HSI, ratio 2.81 | `dma` | 6600 | 0 |
| HSI, ratio 2.81 | `dma`, writes of one | 1500 | 0 |
| HSI, ratio 2.81 | the control, TXDR left empty | 6600 | 1091, 16.5 per cent |
| APB1, ratio 1.0 | `interrupt`, writes of 16 | 1500 | 0 |
| APB1, ratio 1.0 | `dma`, writes of 1, 2, 16 and 255 | 4800 | 0 |
| SYSCLK, ratio 0.25 | `dma`, writes of 2, 16 and 255 | 3300 | 0 |

Every byte of every host row is on the partner, its count, sum and address
matches exact. The control's rate does not follow the length or the speed: 15.0
to 17.4 per cent at every length and speed, a two-byte write as often as a
255-byte one, which is the erratum's own account of a fault at the first two
bytes. Every stall leaves the partner holding exactly the first byte of that
write, its count and sum exact across the batch, and each batch's first stall
shows ISR with BUSY alone, SCL low and SDA high and the transmit stream's count
two beats down. The next tenure after the PE cycle is whole. What the host's
path and the control differ in is the erratum's first clause. Two kernel cycles
of the HSI are 125 ns, 22 core cycles at 180 MHz; that a stream's request and
its one-word store through the bridge fall inside them is inferred from the
stalls, nothing here timing that store. With the first byte in TXDR before the
START that clause cannot arise, under either mechanism: the byte goes to the
shifter at the address's acknowledge, and each request after it asks for one
byte. No Request is longer than 255 bytes, so no write runs through RELOAD.

**A refused write, position by position**: the partner
NACKs through its target byte control the data byte a command names, or parks
at another address for a NACK on the address. Nineteen rows - the address under
writes of one, two and sixteen and under a 1+4 and a 2+4; the first byte of one,
of a 1+4, of two, of a 2+4 and of sixteen; the second of two, of a 2+4 and of
sixteen; the third of three and of sixteen, the seventh and last of sixteen, the
200th and last of 255 - run under `interrupt` and under `dma`, at both speeds, on
the APB1 and on the HSI, each followed by a request naming either: 304 rows a run,
with no `init()` and no PE cycle between a failure and what follows it, since
either would flush TXDR. Each is judged on `start()`'s answer, on `status()` and
on the partner's count, sum, first byte, address matches and word that it
refused. Every row ended in the STOPF that NACKIE down waits for, AUTOEND set or
clear. Under `dma`, over fifteen runs of fifteen:

| refused | rows | right |
|---|---|---|
| the address | 600 | 600, `i2c_nack_addr` |
| a write of one | 240 | 240, `i2c_nack_data` |
| the first byte of two or more | 360 | 360 |
| the second | 360 | 360 |
| a later byte | 720 | 720 |
| a write of two, the address or either byte (counted above too) | 720 | 720 |

The 2280 rows under `interrupt` are right too, and the partner's count is the
byte asked for in every row.

The count that tells an address from a data byte is SxNDTR's: it is
post-decremented when a beat is stored into TXDR (9.3.3), not when direct mode
preloads it (9.3.13), so it says a refill happened.

**Under the preemptive kernel: `test_stm32f4_rubato_fmpi2c`**, the twin of
[i2c.md](i2c.md)'s `test_stm32f4_rubato_i2c` - the same source over this
peripheral - against the same partner's `twi_peer`: `util/i2c_bus.hpp`'s arbiter
(pending depth 4, the per-bus timeout at 20 ms) over the engined `FmpI2cHost<1>`
on PC6/PC7 (DMA1 streams 5 and 2 on channel 2, the APB1 kernel clock, a ratio of
1.0 outside ES0298 2.12.8's band, the Fm+ pad drive on) inside Rubato, the
preemptive kernel type, while TIM2 posts to the highest of the suite's active
objects (together, the pack) every 97, 193 or 389 us and that object's dispatch
spins 300 or 3000 cycles. Every letter runs once with TIM2 silent and six times
under it; **209 verdicts, green in three runs of `z`, and letters `x` in three
more and `q` in ten more**. The pack and the letters are the I2C suites' shared
body (`avrxt/src/apps/rubato_i2c.hpp`), and [platform.md](platform.md) places
the suite among the preemptive kernel's.

- **Where a preemption reaches this host: mostly before its one START store.**
  At the speed in force `start()` waits for nothing (a change of speed adds
  `apply()`'s PE cycle); it arms the engines and then writes CR2
  with START last, so a dispatch above the arbiter landing in it delays
  the START. Letter `x`, 400 writes of 16 bytes: `start()` takes 435 or 436
  cycles with TIM2 silent (the longest 591 to 594), in this image and in a loop of
  400 (the bench's 457 above is another image, and placement and the flash
  accelerator move this figure, so the two are not compared). Under 97 us x 3000
  the interrupt landed inside it 16, 16 and 20 times in three runs, against the 10
  that independent ticks would give (400 x 436 / 17460), 0 to 4 of them with
  ISR.BUSY set, which only the instructions after the START store could see. That
  is up to about twice the independent figure; the letter times no phase, so why is
  not established.
- **Every shape on the engines, with TIM2 silent and under each of its six settings**
  (letter `o`, at 400 kHz against one serve counted to its last byte; a serve is
  the partner's commanded turn as a target):
  the shared body's Requests name no mechanism, and the suite names `dma`
  for every one in a wrapper around `start()`, so a read of one rides its stream,
  a write of one is its store in TXDR alone and a longer write has its stream
  carry the rest. The probe, the reads, the write-then-reads and the
  writes are every one `i2c_ok`, every read byte-exact, the partner's
  count, sum and address matches exact. The 32-byte write 819 to 821 us
  silent and at most 825 under TIM2 (the classic I2C's 761: this peripheral's
  400 kHz row is a ceiling, its SCL slower, as above), the probe 40
  and at most 46.
- **Three speeds and the commanded stretch** (letter `p`): a read of 16, a
  1+4 and a write of 16 byte-exact at 100, 400 and 1000 kHz, the write of
  16 in 1589 to 1610, 429 and 193 to 202 us against the wire's
  1530, 382 and 153 - at Fm+ the partner's polled target stretching each
  byte, as above. The partner's stretch of 1000 us a byte at 100 kHz: a
  read of 8 in 9211 to 9228 us against its nine holds, a write of 8 in
  8991 to 9013 against its eight (the write follows the read at once and
  meets most of one hold more, [i2c.md](i2c.md) has the arithmetic).
- **A NACKed data byte is told from an address not acknowledged, under the
  engines** (letter `q`): a probe and a write to an address nothing acknowledges, the partner
  parked elsewhere, the
  write on the transmit engine, answer `i2c_nack_addr` and the next
  tenure - a probe of 0x5D, where the partner parks - `i2c_ok`; the third
  byte of a six-byte write NACKed answers `i2c_nack_data`, and so does
  the last written byte of a 2+4 NACKed. The partner reports the 2+4's two written
  bytes received and two address matches, what a host that lets go with a STOP
  produces. A write to 0x7A and one to the general call
  answer `i2c_rejected`, the partner, answering the general call,
  matching only the probe that follows - 35 verdicts of 35 in ten runs
  of the letter, and the twin's `z` 209 of 209 in three runs with it. How the
  event vector tells the two apart is "A refused write" above; the
  engineless host does it by its pump's position.
- **The arbiter with three requesters of three priorities** (letter
  `w`): every reply `i2c_ok`, to its requester, in its order, nothing
  rejected, no timeout, the partner's tallies exact, in 5.8 to 6.3 ms a
  pass.
- **The held wire: a park at the speed in force, arbitration lost after a PE
  cycle** - the STM32G0's two signatures, this peripheral being its register
  file ([../stm32g0/i2c.md](../stm32g0/i2c.md)). With the partner holding SDA
  low 60 ms, the tenure posted at the speed in force parks behind BUSY and is
  answered `i2c_timeout` by the arbiter, in 19982 to 20010 us from its
  `start()`, 20 passes of 21. In the other a probe the suite's highest object
  had posted first parked and timed out, the arbiter's `recover()` cleared BUSY,
  and the held tenure's START lost its address at once: `i2c_arb_lost`, 46 us
  from its `start()` and 20047 from its post. In this passage the flood is the
  suite's highest object posting probes to the arbiter at each of TIM2's
  interrupts, paced by the turns of the suite's console object. The same tenure
  at 400 kHz after commands at 100 kHz pays the PE cycle of a change of speed
  before its START and is answered `i2c_arb_lost` in 25 us, every run. Under the
  flood (180 to 722 probes a pass, 721 or 722 of 920 to 931 ticks at 97 us)
  every request was answered exactly once. While SDA is held they answer
  `i2c_rejected`; a probe that reaches the wire after a `recover()` nearly
  always answers `i2c_arb_lost`; after the release they answer `i2c_ok` or
  `i2c_nack_addr`, the next tenure is `i2c_ok` and the arbiter votes idle, every
  pass. That is a START written into the held wire; `start()` writes none: it
  reads the wire first and answers `i2c_bus_busy` or `i2c_line_held`
  ([../st/i2c_v2.md](../st/i2c_v2.md), "A wire that is not free"), which the
  held-wire letter of the preemptive suite accepts beside the codes above - its
  run is owed.
- **The bus error count** rose by one in each pass of letter `p` and
  nowhere else, seven a run, as on the classic I2C beside it
  ([i2c.md](i2c.md) places it at the write that ends the partner's
  counted serve at 100 kHz); "Not covered yet" says what would tell a spurious one
  from a real one.
- **Dark** (letter `i`): every object idle, the arbiter's vote, no time
  event armed, TIM2 stopped with its DMA requests off, the host between
  tenures with ERRIE alone and both DMA request enables clear, both streams
  idle, BUSY clear and PC6 and PC7 reading high on their pads.

## Not covered yet

The driver's own gaps are on the version's page
([../st/i2c_v2.md](../st/i2c_v2.md), "Not covered yet"). This family's:

- **The instance on the other three part classes that carry it** (the F410, F412
  and F413/F423): the driver compiles for all of them, their DMA cells and their
  SMBus half are refused for want of a manual, and no board here carries one.

Implemented, not bench-verified:

- **the version's suite, on any STM32F4.** It has run on the block's model alone.
  Two jumpers, PC6 to PB6 and PC7 to PB7, would run it, on the nets `scl` and
  `sda` of the board's table (`test/st/nets_stm32f4.hpp`): the chip has one
  instance, so the far end is the suite's own two pads, and the letters that need
  a target that answers skip.
- `unstick()` with SysTick stopped: `test_stm32f4_wait` letter d on the
  STM32F446RE would measure it.
- **A real clock change under this driver**, host or client: no suite makes
  one, and the round measured above was made under the family's own driver.
- **The clock round** with the kernel on SYSCLK, `fail_over()`, and a byte waiting
  in TXDR under NOSTRETCH answered busy.
- `fmpi2c_dma_fault`: a buffer at a reserved address under `dma` would stage it.
- Arbitration lost between two controllers: a race wants two STARTs
  committed inside each other's detection window, and on this bench two
  held STARTs released by one STOP serialize
  ([../stm32g0/i2c.md](../stm32g0/i2c.md), "The peer bus", measured
  with this chip's other I2C). What would measure it is a peer releasing
  its START by software at a delay swept across this one's. The status's
  own path is measured: a START into a data line the partner holds low
  loses its address and is answered `i2c_arb_lost` (Bench findings).
- What lengthens a stream's lag. No stop above was timed against the stream's two accesses,
  and the polled lag at 1 MHz reads 99 cycles in one set of runs and 267 in another with nothing
  said of why. A stop dated on the stream's peripheral read and memory store, with a bus trace or a
  counter on the bus matrix, would measure them.
- ES0298 2.12.3's spurious BERR told apart from a real one: the count
  moved under the preemptive kernel's suite, once a pass at a write that
  ends the partner's counted serve at 100 kHz (Bench findings), which the
  partner's re-init inside that byte's acknowledge would explain as a
  misplaced STOP - a real one, counted the same. A scope on the two lines
  at that write would separate them.
- ES0298 2.12.8 in target mode, which the erratum names: the client gives
  its first byte on TXIS and nothing has read this peripheral as a target inside
  the band. The partner's `twi_peer` has no `host_read` (twi_link's extended
  repertoire), and that op on the HSI kernel is what would measure it.
- TIMEOUTB, this peripheral's own cumulative stretch, which only a
  target being read produces: the partner's `twi_peer` has no `host_read`
  (twi_link's extended repertoire) to read this peripheral as a target, and
  that op is what would measure it.
