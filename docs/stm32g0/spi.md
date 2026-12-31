# SPI / I2S (STM32G0)

The STM32G0's SPI is version 3 of ST's block, and its driver and its
document are the version's: **read [../st/spi_v3.md](../st/spi_v3.md)
first**, for what the silicon does, the types and verbs, the examples, the
costs and the bench findings. This page holds what the STM32G0 decides
around the block: which instances a part has, their clocks, interrupt
lines and DMA requests, the pads and the slew classes they reach, and
what each bench board carries.

A program includes `stm32g0/spi.hpp` and writes `Spi<n>`,
`SpiHost<n, pins, ...>`, `SpiClient<n, pins>` and `SpiPins`. Two facts of
this page decide whether it works: the pads named with the alternate
function numbers of the part's data sheet, which nothing in the code can
check, and, on an STM32G0B1 or STM32G0C1, SPI2 and SPI3 sharing one
interrupt vector.

## Documents of record

RM0444 Rev 6: the implementation table (35.4, table 205), the register
boundary addresses (2.2.2, table 6), the APB resets and enables (5.4.11,
5.4.12, 5.4.15, 5.4.16), the I2S kernel clock selectors (5.4.21, 5.4.22),
the interrupt table (12.3, table 61), the DMAMUX requests (table 56), the
pads' OSPEEDR (7.5.3). Data sheets: DS13560 Rev 5 (STM32G0B1), DS12232
Rev 5 (STM32G071), DS12992 Rev 4 (STM32G031), for the alternate functions and the
pads' timing. Errata: ES0548 Rev 3 2.12.1 and 2.12.2 (STM32G0B1), ES0418
Rev 5 2.14.1 and 2.14.2 (STM32G071), ES0487 Rev 6 2.11.1 and 2.11.2
(STM32G031), the same two items in each: BSY may stay high when the SPI is disabled, and at
the end of a transfer in slave mode. The driver's answer to both is on the
version's page.

Code: `stm32g0/spi.hpp`, the family's table of facts and the names, over
`stm32g0/device_tables.hpp`, which reads what each part has off its device
header. Family fixture: `test/family_stm32g0/spi.cpp` and the units that
must not compile, under `brio check stm32g0`. Test suite: the version's,
`test_st_spi_v3`, which no STM32G0 has run ([../st/spi_v3.md](../st/spi_v3.md),
"The suite"); against a second board, `test_stm32_rubato_link` for the host
and the `spi_peer` application for the client.

## The instances

| | SPI1 | SPI2 | SPI3 |
|---|---|---|---|
| on which parts | all | all | STM32G0B1, STM32G0C1 |
| I2S half | yes | STM32G0B1, STM32G0C1 only | no |
| base address | 0x4001 3000 | 0x4000 3800 | 0x4000 3C00 |
| clock gate and reset | APBENR2, APBRSTR2 bit 12 | APBENR1, APBRSTR1 bit 14 | APBENR1, APBRSTR1 bit 15 |
| interrupt | `SPI1_IRQn` (25) | line 26 | line 26 |
| DMAMUX requests, receive and transmit | 16, 17 | 18, 19 | 66, 67 |

`Spi<3>` does not compile on a part without SPI3, nor an I2S verb on an
instance without the I2S half (`Spi<n>::has_i2s_mode`). Table 205 gives
SPI3 and SPI2's I2S under one condition, so the driver's table derives
both from the device header's `SPI3_BASE`.

PCLK runs at HCLK, the APB prescaler being kept at 1, so at 64 MHz the
eight `SpiClock` codes are 32 MHz (`div2`) to 250 kHz (`div256`).

**Line 26 has two names.** It is `SPI2_3_IRQn` where SPI3 exists and
`SPI2_IRQn` elsewhere. A program binds `BRIO_STM32G0_SPI2_HANDLER`
(`stm32g0/device_tables.hpp`), which is whichever vector the part has, and
where it uses both instances calls both bodies there:

```cpp
extern "C" void BRIO_STM32G0_SPI2_HANDLER() {
    if (Bus2::error_isr()) { brio::post<Arb2>(brio::TransferDone{Bus2::status()}); }
    if (Bus3::error_isr()) { brio::post<Arb3>(brio::TransferDone{Bus3::status()}); }
}
```

An excerpt: `Bus2` and `Bus3` are `SpiHost`s with engines on SPI2 and SPI3,
`Arb2` and `Arb3` their arbiters.

A host with engines states the instance's line in the image, and the build
refuses an image that leaves the vector unbound
([platform.md](platform.md)).

**The I2S kernel clock** is chosen by `Spi<n>::i2s_kernel_clock(I2sClock)`:
`sysclk`, `pllpclk`, `hsi16`, or `ckin`, the external I2S_CKIN pad. The
STM32G0B1 and STM32G0C1 have a selector for each instance, in RCC_CCIPR2
(I2S1SEL and I2S2SEL, 5.4.22); the other parts have one for SPI1, in
RCC_CCIPR (I2C2I2S1SEL, 5.4.21), with the same four codes. The verb answers
false on an instance that has no selector.

## The pads

The alternate function numbers are the data sheet's, by package. These are
the pads the bench uses, a working set to start from:

| Instance | SCK | MISO | MOSI | NSS | Where |
|---|---|---|---|---|---|
| SPI1 | PB3 AF0 | PB4 AF0 | PB5 AF0 | PA15 AF0 | every bench board (DS13560 tables 13 and 15) |
| SPI2 | PB10 AF5 | PC2 AF1 | PD4 AF1 | PB12 AF0 | the STM32G0B1RE and the STM32G071RB, LQFP64 (DS13560 tables 15, 17, 18; DS12232 tables 14, 15, 16) |
| SPI2 | PB10 AF5 | PB14 AF0 | PB11 AF0 | PB12 AF0 | the STM32G0B1CB, LQFP48, which bonds neither PC2 nor PD4 (DS13560 tables 12 and 15) |
| SPI2 | PA0 AF0 | PA9 AF4 | PA4 AF1 | PA8 AF1 | the STM32G031K8, LQFP32, which bonds none of the pads above (DS12992 tables 12 and 13); not run |
| SPI3 | PC10 AF4 | PC11 AF4 | PC12 AF4 | - | the STM32G0B1RE (DS13560 table 17); not run |

**What each slew class reaches**, at 2.7 to 3.6 V (DS13560 table 58,
DS12232 table 53, DS12992 table 54, the same rows):

| `PinSpeed` | OSPEEDR | highest output frequency |
|---|---|---|
| `low` | 00 | 2 MHz at 50 pF, 3 MHz at 10 pF |
| `medium`, the driver's default | 01 | 10 MHz at 50 pF, 15 MHz at 10 pF |
| `high` | 10 | 30 MHz at 50 pF, 60 MHz at 10 pF |
| `very_high` | 11 | 60 MHz at 30 pF |

The data sheets characterize the SPI at OSPEEDR 11 and 30 pF (DS13560
table 76, DS12232 table 72, DS12992 table 70): 32 MHz in voltage range 1,
in every role at 2.7 to 3.6 V; below 2.7 V a client that transmits reaches
23 MHz (25 MHz on the STM32G031); 8 MHz in range 2. So a
program that needs more than the medium class's reach names `very_high`,
on a bus short enough to carry it: **on a bus of wires a class too fast
slips bits at any rate**, and the measured table is in
[../st/spi_v3.md](../st/spi_v3.md), "The pads". The errata sheets' SPI
items concern BSY alone, no pad.

**Some pads lack the upper classes.** An FT_c pad "cannot be set to high
speed and to very high speed" (RM0444 7.5.3's note) and obeys OSPEEDR's low
bit alone (DS13560 table 59's note 1, DS12232 table 54, DS12992 table 55):
`low` and `high` both give it 2 MHz at 50 pF, `medium` and `very_high`
both 10 MHz. They are the USB Type-C lines, and some carry an SPI2 signal:

| Part | FT_c pads with an SPI2 signal | the others |
|---|---|---|
| STM32G0B1 (DS13560 table 12) | PD0 (NSS) | PD2 |
| STM32G071 (DS12232 table 12) | PB15 (MOSI), PA8 and PD0 (NSS) | PD2 |
| STM32G031 (DS12992 table 12) | none | none |

The driver does not check it: a `Config` naming `high` for a MOSI on the
STM32G071's PB15, or for SCK with the select claimed on PD0, puts that pad
at its slow class.

## On the STM32G0B1RE

Two wirings share SPI1's pads and exclude each other: SPI1 to SPI2 on the
board itself, the link the version's suite wants, or SPI1 to a second board.
The version's page is measured here, over both, unless it names another chip.
SPI2's I2S half gives the I2S link its receiver.

## On the STM32G0B1CB

WeAct's board ([../boards/weact-g0b1cb.md](../boards/weact-g0b1cb.md)). The
die is the STM32G0B1RE's, so the instances, the I2S and every refusal are the
same; the package moves SPI2's MISO and MOSI to PB14 and PB11 (the table
above).

Its partner is an STM32H523CE running the STM32H5's `spi_peer` on its SPI1,
over 11 cm of wire. Measured with this board the host:

- **Every code is exact both ways to PCLK/2 = 32 MHz**, twenty runs of
  twenty, with SCK and MOSI at `medium`. The data sheets promise less on this
  link: 10 MHz, the medium class's reach at 50 pF.
- **The default class is the one that works here.** At `very_high` and at
  `high` SCK the far client double-clocks, at 250 kHz already; the figures
  are in [../st/spi_v3.md](../st/spi_v3.md), "The pads".

## On the STM32G071RB

There are two instances and not three: `Spi<3>` does not compile, SPI2's
line is `SPI2_IRQn`, and the I2S is SPI1's alone. The rate on the wire is
measured on this chip at every code, beside the STM32G0B1RE's
([../st/spi_v3.md](../st/spi_v3.md), "The rate on the wire").

## On the STM32G031K8

The same two instances. On the LQFP32 SPI2 is on pads of its own (the table
above). What the block shows with no wire was measured on this die: the
registers' reset values, the forced DS code, the seventeen configuration
fields that take a write with SPE set and the driver's refusal of each, the
mode fault of an NSS pad left out of its alternate function, the disable
procedure, and `spi_rate_for()` at the clock ladder's rates.

## Not covered yet

The driver's own gaps are on the version's page
([../st/spi_v3.md](../st/spi_v3.md), "Not covered yet"). This family's:

**Driver gaps:**

- **no check that a pad can take the class asked.** Which pads are FT_c is
  the data sheet's pin table, and no device header carries it. The table
  of bonded pads ([port.md](port.md)) does not hold each pad's structure;
  the check is born with that column.

**Implemented but not bench-verified:**

- **SPI3, on any board.** Its pads are not wired; the family fixture
  compiles it, and its DMAMUX requests are table 56's.
- **the version's suite, on any STM32G0.** It has run on the block's model
  alone. Four jumpers from SPI1 to SPI2 on the pads of the table above would
  run it on each board, the STM32G031K8 included.
- **a link of any kind on the STM32G071RB and the STM32G031K8**: neither had
  SPI2 wired to SPI1 nor a second board. The frame sizes, the four uses of
  NSS, the CRC, TI mode, the overrun, the I2S and every exchange with
  another chip are measured on the STM32G0B1 alone.
