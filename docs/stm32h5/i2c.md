# I2C (STM32H5)

The STM32H5's I2C is version 3 of ST's block, and its driver and its document
are shared with version 2: **read [../st/i2c_v2.md](../st/i2c_v2.md) first**,
for what the silicon does, the types and verbs, the examples and every rule of
calling. This page holds what the STM32H5 decides around the block - its
instances, kernel clocks, interrupt lines, pads and drive - and what was
measured on this chip. I3C (RM0481 ch. 54) is another block and not driven here.

A program includes `stm32h5/i2c.hpp` and writes `I2c<n>`,
`I2cHost<n, pins, ...>`, `I2cClient<n, pins>` and `I2cPins`. Two facts of this
page decide whether it works: each instance has two interrupt lines, and both
are bound; and the kernel clock a host names must be running (below).

A bus on the pads of the bench boards, the DMA channels of the GPDMA (an
excerpt: `P` is the platform and `Arb`'s users are the version page's):

```cpp
constexpr brio::I2cPins bus_pins{
    .scl = {'B', 6, brio::PinFunction::af4},   // I2C1_SCL (DS14258 table 15)
    .sda = {'B', 7, brio::PinFunction::af4},   // I2C1_SDA
};
using Bus = brio::I2cHost<1, bus_pins, brio::DmaTxEngine<1, 0>, brio::DmaRxEngine<1, 1>>;
using Arb = brio::I2cBus<Bus, P, 4, brio::BusPassThrough, brio::ticks_from_ms<P>(20)>;

extern "C" void I2C1_EV_IRQHandler() {
    if (Bus::isr()) { brio::post<Arb>(brio::TransferDone{Bus::status()}); }
}
extern "C" void I2C1_ER_IRQHandler() {
    if (Bus::error_isr()) { brio::post<Arb>(brio::TransferDone{Bus::status()}); }
}
extern "C" void GPDMA1_Channel0_IRQHandler() {
    if (Bus::dma_isr()) { brio::post<Arb>(brio::TransferDone{Bus::status()}); }
}
extern "C" void GPDMA1_Channel1_IRQHandler() {
    if (Bus::dma_isr()) { brio::post<Arb>(brio::TransferDone{Bus::status()}); }
}
```

`DmaTxEngine<1, 0>` is GPDMA1's channel 0, `DmaRxEngine<1, 1>` its channel 1
([dma.md](dma.md)), at the priority `low_weight_high`.

## Documents of record

| Document | What is used |
|---|---|
| RM0481 Rev 6, ch. 53 (I2C) | the block; 53.3 table 578 (the four instances), table 593 (the two lines) |
| RM0481 Rev 6, ch. 10, 11, 14, 16 and 18 | 10.8.5 and table 108 (what wakes a Stop at which scale, [pwr.md](pwr.md)); 11.8.29 and 11.8.32 (the gates), 11.8.43 (RCC_CCIPR4, I2CnSEL); 14.5.9 (SBS_PMCR's PBx_FMP); the GPDMA and table 142's requests ([dma.md](dma.md)); table 157's wake-up lines ([exti.md](exti.md)) |
| DS14258 Rev 6 | tables 15 and 16 (the alternate functions, 38 I2C cells extracted into `brio/stm32h5/device_tables.hpp`); the pin table's FT_f structures; table 21 (the kernel clock's ceiling); tables 45 and 46 (the HSI's and the CSI's accuracy); table 59 (a pad's VOL, with and without the Fm+ drive); 5.3.33 and table 111 (tAF, 50 to 160 ns) |
| DS14540 Rev 3 | the STM32H523: tables 14 and 15 (18 I2C cells extracted beside DS14258's) and the pin table's structures |
| ES0565 Rev 9, ES0621 Rev 3 | 2.14.1 to 2.14.3, and the same three items as 2.13.1 to 2.13.3 on the STM32H523/H533; the driver's answers are on the version's page |

Code: `stm32h5/i2c.hpp`, the family's table of facts and the names, over
`stm32h5/device_tables.hpp`. Family fixture: `test/family_stm32h5/i2c.cpp` and
the units that must not compile, under `brio check stm32h5`. Test suite: the
version's, `test_st_i2c_v2`, which has passed on an STM32H562RGT6.

## The instances

| | I2C1 | I2C2 | I2C3 | I2C4 |
|---|---|---|---|---|
| on which parts | all | all | all but the H503 | the H562/H563/H573 and the H5Ex/H5Fx |
| PCLK | APB1 | APB1 | APB3 | APB3 |
| EXTI line of the wake | 21 | 22 | 23 | 52 |

Table 578 gives every instance every feature: the independent clock, the SMBus
half, the wake from Stop. Each has an event line (RXNE, TXIS, STOPF, TC, TCR,
ADDR, NACKF) and an error line (BERR, ARLO, OVR, PECERR, TIMEOUT, ALERT), table
593, so a program binds two vectors. The driver is refused by name on the H503
and the H5Ex/H5Fx, whose manuals were not read. The DMA requests are table
142's ([dma.md](dma.md)).

**The wake from Stop** needs the HSI or the CSI as the kernel clock (a PLL
output stops in Stop, RM0481 11.4.9) and a Stop at SVOS3: table 108 gives the
I2C no wake at SVOS4 or SVOS5 ([pwr.md](pwr.md), "What wakes a Stop"), and
nothing in the code checks the scale. The EXTI's direct lines are unmasked out
of reset, so WUPEN is all there is to write.

## The kernel clock

`init()` takes the kernel: `I2cClock::hsi` (the default: the HSI through HSIDIV,
32 MHz unless the core runs from the HSI, "What decides correctness" above; the
bus rate stays put when the core's moves, and it is a clock the wake from Stop
takes), `I2cClock::pclk` (APB1's for I2C1 and I2C2, APB3's for I2C3 and I2C4: 4
ns of resolution at 250 MHz, within DS14258 table 21's ceiling at every scale),
`I2cClock::csi` (4 MHz, which `init()` starts) or `I2cClock::pll3_r` (code 01:
PLL3's R output, or PLL2's R on the H543/H553 under the name `i2c_pll2_r<>`,
which exists there alone (`neg/i2c_pll2_r_absent.cpp`), at the rate the
program's `Clock` type names for it in `PllOutputs`, [clock.md](clock.md)). A
CSI that `init()` started comes back after a Stop with the sleep site's
`resume_clock()`, the I2C answering with no new `init()` (`test_stm32h5_pll`
letter g); a plain `SysClock::init()` later turns it off unless the type uses
it, and asks for every driver to be set up again. The PLL output is checked at
`init()`, which answers false where the type does not run it, and its rate is
read from the type there, so `commit()` keeps it; table 21 gives the I2C the
PLL's own ceiling at every scale, which the type already enforces. The pair runs
PLL3's R at 50 MHz: the three speeds at the arithmetic's floor plus the 29 to 33
cycles the bus adds, as on the PCLK (one crystal's clocks), and every byte both
ways on both instances and both engines at Sm and Fm.

The chooser refuses a speed below ES0565 2.14.1's floor (4 / 10 / 20 MHz) or
53.4.3's two conditions, and one whose fields do not fit: at 250 MHz Sm's setup
condition wants tr(max) + tSU;DAT(min) = 1250 ns of tSCLDEL, and the field holds
16 x 16 kernel periods, 1024 ns - so with the standard's figures the PCLK makes
Sm only up to 204.8 MHz. A bus that states its rise time gets Sm there, as the
pair's does. The erratum's floor stays a refusal although the bench did not
reproduce the fault: a fault not reproduced on two boards proves nothing about
the erratum's population.

Unmeasured, the chooser charges tSYNC1 + tSYNC2 its floor (two kernel
periods and tAF(min) an edge, tAF(min) in whole kernel periods rounded
down) and the requested rate is a ceiling. On the bench pair (1.5 kOhm,
two boards, flying wires) the period measured on the pad runs
27 to 30 core cycles (108 to 120 ns) over a floor that charges tAF(min)
exactly, on the PCLK, whose rate is the core's own: the edges' slopes, the filters'
delay past tAF(min) and the synchronization's spare kernel period
together. Charged whole to SCL's rise to VIH (1.2 x R x C from 0 V), that
bounds the bus at 67 pF; the standard's tr (30 % to 70 %, 0.85 x R
x C) is then at most 85 ns, within Fm+'s 120 ns, which 1.5 kOhm would miss
only above 94 pF. On the HSI the same excess sits inside the HSI's 1.6 %
(DS14258 table 45 over -20..105 C and the supply, [clock.md](clock.md)'s
table), so the HSI's three speeds run at about 97, 377 and 866 kHz without
the bus being read off them.

A bus that states its edges, for the 250 MHz PCLK (the figures of the bench
pair; setup is Sm's 250 ns because one statement serves the three speeds):

```cpp
if (!Bus::init(clock, brio::I2cClock::pclk, {},
               brio::I2cBusTiming{.rise_ns = 100, .fall_ns = 120, .setup_ns = 250, .sync_ns = 0})) { ... }
```

Under a `DynamicClock` the kernel moves with the core on the PCLK alone: the
pack holds the HSI's divider and PLL3 still ([clock.md](clock.md)).

## The pads

`i2c_pins_valid(n, p)` checks each named pad's bonding (by pin on the LQFP48,
LQFP64 and LQFP100, by port on other packages) and, on the STM32H562, H563 and
H523, the data sheet's cell for the signal, so a wrong alternate function does
not compile there; on other parts the program is trusted. The suite's pads:
I2C1 on PB6 and PB7, I2C2 on PB10 and PB12, all AF4. The analog filter's delay
is 50 to 160 ns (DS14258 table 111).

**The 20 mA drive is the instance's** (I2C_CR1.FMP). SBS_PMCR's
PB6_FMP..PB9_FMP are for a pad "not used by I2C peripheral ... to drive a LED"
(14.5.9) and are not written. FMP keeps its value while PE is set, so
`fast_plus_drive()` writes it inside a PE cycle, between tenures
([../st/i2c_v2.md](../st/i2c_v2.md), "The two versions"). Every SCL and SDA cell of DS14258's tables sits on
an FT_f pad, which has the drive. DS14540's do not: on the STM32H523, PB3
(I2C2's SDA), PB4 (I2C3's SDA) and PB12 (I2C2's SDA) are FT_h and PD6 and PD7
FT_sh, so a host's `fast_plus_drive(true)` leaves FMP clear when its SCL or SDA
is one of them (`fast_plus_drive_offered`, false there). Table 59 holds a pad's
VOL at 0.4 V up to 8 mA from 2.7 V, and an FT_f pad's with the drive up to
20 mA, so a bus needs it when its pull-ups draw more than 8 mA at 0.4 V: under
about 360 Ohm at 3.3 V. The bench pair's 1.5 kOhm draw 1.93 mA, and Fm+ runs
there at the same period with and without it.

## Bench findings

Measured with this family's own host over the same registers and the same
interrupts, not with the shared driver, whose own findings are on the version's
page ([../st/i2c_v2.md](../st/i2c_v2.md), "Bench findings"): between two STM32H562
boards, each in turn the host with the other running `twi_peer`, ten runs with
each and more; the last section is an STM32H523CE against an STM32G0B1CB.

**What it costs the core** (measured as the cycles a tenure steals from a
calibrated main loop, so every entry and exit counts, at a steady speed and with
the tick paused; [benchmark.md](../design/benchmark.md) describes the
instrument). The glue in these figures is the measuring program's: its dispatch
to the live host and an entry count, eleven instructions an entry, where a
program's glue posts `TransferDone` instead. b is the pump's cost of a byte, F
what a half costs beyond its N - 1 byte entries (`start()` and the STOPF entry),
E the engines' whole cost; the range is twenty runs, ten with each board as the
host, at Sm, Fm and Fm+ alike but for a write's F and short E at Sm, a dozen
cycles and two cycles higher:

| | b | F | E, 2 bytes | E, 32 bytes |
|---|---|---|---|---|
| write | 90 to 91 | 340 to 343 (Sm: 352 to 354) | 378 to 379 (Sm: 380 to 381) | 388 to 390 |
| read | 82 | 324 to 328 | 370 to 371 | 400 to 401 |

With design/i2c-bus.md's inequality E - F <= (N - 1) x b - the pump
taking no entry for a write's first byte nor a read's last - the engines
cost the core less from two bytes written (the shortest write they carry:
a write of one starts no channel) and from two read, at every speed in
every run. A request at another speed than the last costs `start()` a PE
cycle and a TIMINGR store more, which these figures leave out. A byte
leaves the pump eight bus periods of slack before SCL would stretch
(53.4.7), 2000 core cycles at Fm+ against b's hundred, so with no other
interrupt between its entries the pump never stretches the clock. The 32-byte tenures' wall times
agree with it: on the pump as long as on the engines within 104
cycles at Fm+ and 302 at Sm, a difference the HSI's rate wandering
between two tenures can make and no table bounds.

- **The refusals**: the sixteen reserved addresses answered
  `i2c_rejected` with no START; against a target acknowledging every
  address and the general call, that target counted one match: the legal
  address sent after the sixteen. `dma` on an engineless host refused; on
  the CSI only Sm; the 250 MHz PCLK refused by `init()` with the
  standard's edges and taken with the pair's stated bus, all three speeds
  offered.
- **The timing on the wire**: SCL's period, measured on the pad,
  between the arithmetic's floor and the derived ceiling (the HSI's 1.6 %
  over -20..105 C and the CSI's 5.6 % over 0..85 C in the bounds,
  [clock.md](clock.md)'s table): on the HSI 2561 to 2569, 661 to 665
  and 288 to 289 core cycles at Sm, Fm and Fm+ (about 97, 377 and 866
  kHz); on the PCLK with the stated bus 2528 to 2530, 661 to 663 and 283
  to 285, 27 to 30 cycles over the nominal floor, which bounds the bus at
  60 to 67 pF; on the CSI at Sm 2614 to 2624, 90 to 100 cycles (360 to
  400 ns) over its floor - about a quarter of a microsecond a period of
  the CSI's synchronization beyond the edges the PCLK shows; on PLL3's R
  at 50 MHz (ten runs more with each board as the host) 2554 to 2555, 664
  to 665 and 283 to 287 against floors of 2524, 634 and 254, 29 to 33
  cycles over the floor, as on the PCLK (one crystal's clocks), the bus at
  65 to 74 pF.
- **The hosts on PLL3's R**:
  I2C1 and I2C4, on the interrupt and on the GPDMA, against the peer's
  I2C1 and I2C4 at Sm and Fm, 16 actions and 48 tenures a run, every one
  exact at both ends; Fm+ printed, exact every run; the kernel field
  reads 01 and `kernel_hz()` the type's 50 MHz.
- **The address NACK**: every shape on I2C1 and I2C4, interrupt and dma, ends
  `i2c_nack_addr` in one interrupt, TXDR empty and no channel claimed after.
  I2C2 on PB10/PB12, up on the pads' own pull-ups, the same at Sm on the
  interrupt. I2C3 on PA8/PC9 cannot run on either STM32H562 board: PA8 reads low
  under the pad's pull-up and its pull-down alike. On both STM32H562 boards PA8
  goes through 10 kOhm to the microSD socket's card-detect contacts, which here
  hold it to ground - stronger than the pad's 30..50 kOhm pull-up (DS14258 table
  58); a pushed-pulled PA8 is not affected. These packages bond no other I2C3
  SCL.
- **Integrity**: five host configurations (I2C1 and I2C4, each on the
  interrupt and on the engines, and I2C4's engined host on the interrupt)
  against I2C1 and I2C4 clients at Sm, Fm and Fm+ - thirty actions of
  three tenures each, a write of 16, a read of 16 and a write of 2 then a
  read of 16: exact at both ends, one repeated START each, and every tenure
  in the interrupts counted above (16, 16 and 18 on the pump; 1, 1 and 2 on
  the engines).
- **NACKs**: a byte refused mid-write by the peer's client under byte
  control (`byte_control()`, `answer_byte()`) ends `i2c_nack_data`, the
  transmit channel given back for the next tenure.
- **Stretching**: at Fm on the HSI, a target holding 400 us at the
  match and before each byte: a write of eight takes 3253 to 3256 us (eight
  holds and some twenty periods of the wire), a read 3654 to 3657 us (nine),
  every byte intact on both mechanisms.
- **10-bit addressing**: a write, a read with the complete header and a
  write-then-read with HEAD10R, exact; ADDCODE reads 0x7A for 0x2C5; a
  header nobody answers ends at one NACK and one STOP.
- **The rates with a target**: 255-byte writes exact, the period 2561 to 2570,
  662 to 664 and 288 to 289 core cycles at the three speeds - the same as the
  address phase's, so the target never stretched - and at Fm+ the same with and
  without the FMP drive on both ends.
- **The automatic clears**: as "What the silicon does" says; without
  ADDRACLR the first write stood 56.2 to 56.9 ms, until the target's deadline.
- **ES0565 2.14.1**: staged with this host's setup time forced to 125
  ns and to 94 ns into a target on the CSI's 4 MHz (250 ns a period): no
  fault in 64 bytes at either; the controls (the same words into a 32 MHz
  target, the host's own word into the 4 MHz one) exact.
- **This board's client**: written and read by the peer's host, exact,
  polled; driven from its two vectors (`isr()` on the event line,
  `error_isr()` on the error line) the same eight-byte write took 10
  event entries and the read 12, the error line armed and never
  entered.
- **The wake from Stop**: this board's client (I2C1 on the HSI) armed
  with `wake_from_stop()`, the device put in Stop at SVOS3 with the tick
  paused. The peer's host waits 20 ms from the rendezvous (an address-only
  tenure this board sends to nobody, which the peer sees as the bus going
  busy) and then writes eight bytes. Its address match wakes the device:
  PWR's Stop flag reads set (the device did stop), ADDR stands at the wake
  with SCL held, one interrupt. Once the clock is back the program answers
  the match and the eight bytes arrive whole in the same tenure; the peer's
  host answers `i2c_ok`.
- **Under contention**: ten 255-byte writes and ten 255-byte reads at
  Fm+ on the engines with twelve copy engines (GPDMA memory-to-memory
  blocks) running back to back on the other channels: every byte at both
  ends, `i2c_ok`, one interrupt a tenure, no receive channel late at STOPF.
  With the copies at `high`, above the receive channel and started once
  it has one byte left to read, 48 short reads (32 of one byte, 16 of
  four) came late at STOPF 48 of 48 in every run, and each ended `i2c_ok`
  with every byte the peer's, in one interrupt: the bounded wait at STOPF
  let the last byte land each time, and no read ended `i2c_dma_fault`.
- **A transfer error on the engines**: a write whose channel reads
  past the SRAMs ends `i2c_dma_fault` in 13868 to 13919 cycles and a read
  whose channel writes to the core's private bus in 19761 to 19851,
  against a bound of 52500 (the whole tenure's wire and 1000 cycles); the
  bus is released within a byte and the STOP (SCL and SDA high, BUSY
  clear), the peer sees one address match and one STOP in each
  direction, and the next tenure on the same engines runs exact with no
  `recover()`. Between the two the instance had gone through another host's
  `init()`, whose reset takes away the DMA request a failed write leaves
  ([../st/i2c_v2.md](../st/i2c_v2.md), "The two mechanisms").
- **Held lines**: a write into a target stretching SCL 60 ms at the address has
  no completion within 20 ms (no time-out armed), and `recover()` under the held
  SCL reads PE back clear and leaves the host idle; an SDA the peer pulls low
  under a high SCL leaves BUSY standing, and a PE cycle clears it with the line
  still held; when the peer lets SDA go (a STOP on the wire) BUSY clears and the
  next tenure runs exact with no `recover()`; `unstick()` frees an SDA held for
  three SCL falls in three pulses, the peer counting three. A START written into
  that BUSY bus parks with no answer in 20 ms, and one written after the PE
  cycle loses its address's first one bit, `i2c_arb_lost`: the reason `start()`
  reads the wire first. In ten runs with each board as the host, right after
  that `recover()`, under the hold, a probe of an address nobody holds is
  answered `i2c_line_held` inside `start()` with the peer taking no byte, and
  `unstick()` inside the stretch answers `i2c_unstick_clock_held`, SCL still
  held when it returns and SDA high; a request into the held SDA is answered
  `i2c_bus_busy` inside `start()` in 425 us every run (its watch of BUSY), the
  next after the PE cycle `i2c_line_held` at once, the peer counting no SCL
  fall; the next tenure after each runs exact.

### `unstick()` without SysTick, on the STM32H523CE

`test_stm32h5_wait` letter c, I2C2, twenty runs, no failure: with SysTick
stopped `unstick()` answers `i2c_unstick_untimed`, both pads still the
peripheral's; with it running, 0 on the healthy wire.

### The STM32H523CE against an STM32G0B1CB

The STM32H523CE board's partner is an STM32G0B1CB running the STM32G0's
`twi_peer` on its I2C1 (PB8 SCL, PB9 SDA at AF6), 11 cm of wire and the 1.5 kOhm
pull-ups, twenty runs of twenty with the H523 the host.

What this partner measures that the STM32H562 peer could not: a TARGET OF
ANOTHER FAMILY on every shape the host has. Writes, reads and combined
tenures exact at Sm, Fm and Fm+ on the interrupt and the engines;
255-byte writes at the three speeds, the SCL period equal to the address
phase's (2558 to 2560, 661 and 288 of the host's core cycles at Sm, Fm and
Fm+), so the G0's target never stretched either; 10-bit addressing
against the G0's OA1 in 10-bit mode, ADDCODE 0x7A for 0x2C5; a target
acknowledging every address that counted one match, the legal one; and a
stretch of 400 us held by a core counting on its HSI16 (393.9 to 407.5 us by
DS13560 table 44): a write of eight in 3264 to 3270 us, a read in 3668 to 3673.

## Not covered yet

The driver's own gaps are on the version's page
([../st/i2c_v2.md](../st/i2c_v2.md), "Not covered yet"). This family's:

- **The H503 and the H5Ex/H5Fx** are refused by name; the pads of packages
  other than the LQFP48, LQFP64 and LQFP100 are checked for bonding by the port
  alone.
- **The Stop's scale** is the program's duty: a Stop at SVOS4 or SVOS5 with the
  wake armed does not wake.

Implemented, not bench-verified:

- The version's suite above 100 kHz: it has run over the pads' own pull-ups,
  which allow no more.
- I2C3 on the wire: its only SCL on these packages, PA8, is held low by the
  STM32H562 boards' 10 kOhm to the microSD card-detect contacts (above); a
  pull-up of about 2.2 kOhm on PA8, or a board with PA8 free, would measure it.
- The SMBus alert on the wire, and ES0565 2.14.3's sequence.
- The wake from Stop on the CSI kernel, with ADDRACLR, or with a Stop entered
  while a tenure to this target is in flight.
- The client under a dynamic clock. The host's TIMINGR on the bus clock is read
  at each of four rates by `test_stm32h5_clock` letter c, with no bus behind it.
