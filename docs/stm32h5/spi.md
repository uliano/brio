# SPI (STM32H5)

The STM32H5's SPI is version 5 of ST's block, and its driver and its document
are the version's: **read [../st/spi_v5.md](../st/spi_v5.md) first**, for what
the silicon does, the types and verbs, the examples, the costs and the
block's bench findings. This page holds what the STM32H5 decides around the
block: which instances a part has and of which class, their kernel clocks,
interrupt lines and DMA requests, the pads and what they carry, and what was
measured on each bench board.

A program includes `stm32h5/spi.hpp` and writes `Spi<n>`, `SpiHost<n, pins,
TxEngine, RxEngine, kernel>`, `SpiClient<n, pins, kernel>` and `SpiPins`. Two
facts of this page decide whether it works: the rate a request names divides
the kernel clock, by default the HSI's 32 MHz and not the core's 250 MHz, and
the pads are named with the alternate functions of the part's own data sheet,
which differ between the STM32H562 and the STM32H523.

## Documents of record

| Document | What is used |
|---|---|
| RM0481 Rev 5 | 58.3 table 645 (the instances and their classes); 11.8.42 (RCC_CCIPR3, SPIxSEL), 11.8.44 (RCC_CCIPR5, CKPERSEL, which the header spells CKERPSEL); 13.3.10 (a pad in its alternate function sampled into IDR); 16.8.12 (BNDT's 16 bits) and table 142 (the GPDMA's requests, [dma.md](dma.md)) |
| DS14258 Rev 6 (STM32H562/H563) | tables 15 and 16 (the alternate functions, extracted cell by cell into `brio/stm32h5/device_tables.hpp`); table 21 (the kernel clock's ceiling by voltage scale); table 45 (the HSI's calibration and drift); table 115 (the SCK ceilings) |
| DS14540 Rev 3 (STM32H523) | tables 14 and 15 (the alternate functions), table 20 (the kernel ceilings) and table 109 (the SCK ceilings), DS14258's figures |
| ES0565 Rev 9, 2.18.1 to 2.18.4; ES0621 Rev 3, 2.17.1 to 2.17.4 | the SPI's errata on the STM32H562 and on the STM32H523, the same four; the version's page says what each asks |

Code: `stm32h5/spi.hpp`, the family's table of facts and the names, over
`stm32h5/device_tables.hpp`, which reads what each part has off its device
header. Family fixture: `test/family_stm32h5/spi.cpp` and the units that must
not compile, under `brio check stm32h5`. Test suite: the version's,
`test_st_spi_v5`, which no STM32H5 has run ([../st/spi_v5.md](../st/spi_v5.md),
"The suite").

## The instances

| | SPI1 | SPI2 | SPI3 | SPI4 | SPI5 | SPI6 |
|---|---|---|---|---|---|---|
| frames | 4..32 bits | 4..32 bits | 4..32 bits | 4..16 bits | 4..16 bits | 4..16 bits |
| FIFOs, each way | 16 bytes | 16 bytes | 16 bytes | 8 bytes | 8 bytes | 8 bytes |
| I2S half (not driven) | yes | yes | yes | no | no | no |
| base address | 0x4001 3000 | 0x4000 3800 | 0x4000 3C00 | 0x4001 4C00 | 0x4400 2000 | 0x4001 5000 |
| clock gate | APB2ENR bit 12 | APB1LENR bit 14 | APB1LENR bit 15 | APB2ENR bit 19 | APB3ENR bit 5 | APB2ENR bit 20 |
| interrupt | 55 | 56 | 57 | 82 | 83 | 84 |
| GPDMA requests, receive and transmit | 6, 7 | 8, 9 | 10, 11 | 47, 48 | 49, 50 | 51, 52 |

The addresses (the Non-secure aliases) and the interrupt lines are the
STM32H562's header's. Every part has SPI1 to SPI3; the header declares SPI4
from the H523 and the H533 on, and SPI5 and SPI6 on the H562, H563 and H573
(and on the H5Ex/H5Fx). An instance the part has not got does not compile, and
neither does any SPI on the H503 and the H5Ex/H5Fx, whose manuals were not
read. DRDS, `SpiHost::Config::sample_late`, exists where the header declares
the bit: among the parts driven here, on the H543 and the H553.

A block on the engines is at most 65535 bytes, BNDT's 16 bits: 32768 frames
of 9..16 bits, 16384 of 17..32. The host puts its receive channel at the
priority `high` and its transmit channel at `low_weight_high`
([dma.md](dma.md)).

Autonomous operation in Stop is not on this silicon (table 645: "No" for both
classes); the SPI's security and privilege attributes are GTZC's (chapter 5),
outside this driver.

## The kernel clock

The kernel clock may reach 125 MHz at VOS0, 100 at VOS1, 75 at VOS2 and 50 at
VOS3 (DS14258 table 21), so an SPI cannot run on the boards' 250 MHz bus
clock. The task's last template parameter names its source:

| `SpiKernel` | SPI1..3 | SPI4..6 | Runs |
|---|---|---|---|
| `hsi`, the default | through per_ck | yes | always: 32 MHz, unless the clock task divides the HSI otherwise |
| `csi`, `hse` | no | yes | under a clock task that runs that root |
| `pclk` | no | yes (SPI4 and SPI6 PCLK2, SPI5 PCLK3) | always; within the ceiling only at a slow core |
| `pll1_q`, `pll2_p`, `pll3_p` | yes | no | where the program's `Clock` type names the output's rate (`PllOutputs`, [clock.md](clock.md)) |
| `pll2_q`, `pll3_q` | no | yes | the same |

Out of reset SPI1..3 select PLL1's Q output, which does not run unless the
`Clock` type asks for it; `init()` writes the selector the type names. The
H543 and the H553 have no PLL3.

**per_ck is shared.** SPI1..3 reach the HSI through it, a clock selector in the
RCC (CKPERSEL) that other peripherals use too: `init()` finds it at its reset
selection, the HSI, or answers false, and never writes it.

Each rule is a compile error, for the host and the client alike
(`neg/spi_kernel_csi_on_spi1.cpp`, `spi_kernel_above_ceiling.cpp`,
`spi_kernel_hse_not_running.cpp`, `spi_client_kernel_above_ceiling.cpp`,
`spi_kernel_pll_not_run.cpp`, `spi_kernel_pll_above_ceiling.cpp`,
`spi_kernel_pll_wrong_class.cpp`). A clock task that runs the HSI undivided,
64 MHz, at VOS3 puts the default above that scale's 50 MHz: it does not
compile, and a PLL output at 50 MHz or less is SPI1..3's other way. A PLL
output above the ceiling does not compile though the PLL itself could make it.

The host's rates divide the source exactly: SPI1 on PLL2's P at 80 MHz makes 5
MHz at `/16`. Measured: SPI1 on PLL1's Q, PLL2's P and PLL3's P and SPI6 on
PLL2's Q and PLL3's Q make 1024 frames in 1024 x 128 kernel periods to within
14 core cycles (`test_stm32h5_pll` letter d, [clock.md](clock.md)).

**Under a dynamic clock** the HSI, the CSI, the HSE and the kernel PLLs hold
still: the clock's list keeps the HSI's divider, and PLL2 and PLL3 are not
touched by a switch ([clock.md](clock.md), "The switch is a sequence of its
own"), so SCK keeps its rate. A host on the bus clock moves with the core, and
a list with a rate above the ceiling at its scale does not compile
(`neg/spi_bus_clock_above_the_ceiling_at_a_rate.cpp`): a clock that reaches
250 MHz keeps its SPIs off the bus clock. A host the clock does not list as
its user does not compile
(`neg/spi_host_not_listed_by_the_dynamic_clock.cpp`). What the host does at a
switch is the version's page, "Under a dynamic clock".

## The pads

Each named pad is checked against the build's package and, on the STM32H562
and the STM32H563, against DS14258's cell for that signal; on the STM32H523
against DS14540's. On the other parts the function number is the program's
word. The two sheets differ: SPI1's MOSI on PB15 at AF6 is an STM32H523 cell
and not an STM32H562 one, SPI2's RDY on PB11 the reverse, and each refusal is
a unit that must not compile. Pads the benches use:

| Instance | SCK | MISO | MOSI | NSS | RDY | Where |
|---|---|---|---|---|---|---|
| SPI1 | PA5 AF5 | PA6 AF5 | PA7 AF5 | PA4 AF5 | PA8 AF5 | the links to a second board |
| SPI1 | PB3 AF5 | PB4 AF5 | PB5 AF5 | PA15 AF5 | PA8 AF5 | the version's suite, the host |
| SPI2 | PB13 AF5 | PB14 AF5 | PB15 AF5 | PB12 AF5 | PC0 AF7 | the version's suite, the client |
| SPI6 | PA5 AF8 | PA6 AF8 | PA7 AF8 | PA4 AF8 | none bonded | the links between two STM32H562 |

RDY: SPI1's is on PA8, PB2 and PE11 (the LQFP100), SPI3's on PA0 and PE0,
SPI6's on PH4 and PH5 alone, which neither the LQFP64 nor the LQFP100 bonds.
SPI5's SCK pads, PF7 and PH6, are bonded on neither. The whole map is
`spi_pads[]` in `brio/stm32h5/device_tables.hpp`.

**PA8 is not a free pad on the two STM32H562 boards**: 10 kOhm to the microSD
socket's card-detect contacts hold it to ground, stronger than the pull the
host gives it ([../boards/weact-h562rg.md](../boards/weact-h562rg.md)). A host
with an active-low RDY there reads "ready" while no client drives the wire;
with an active-high one an undriven wire holds it back, as the driver means.

**What the pads carry** (DS14258 table 115, DS14540 table 109):

| | VDD from 2.7 V | from 1.71 V | the exception |
|---|---|---|---|
| a master's SCK | 135 MHz | 120 MHz | 3 MHz on PB13 |
| a slave that transmits | 43 MHz | 41 MHz | 6 MHz on PB14 |

The driver does not know VDD, so its ceiling for a host's SCK is 120 MHz, and
3 MHz on PB13. The slave transmitter's is set by the far host's rate and is
not checked. PB13 and PB14 are the UCPD's pads too: their dead-battery
pull-downs are released by the pads' configuration. They have two output
speeds and not four, told apart by OSPEEDR's low bit (DS14540 table 65: 2 MHz
at 50 pF and 10 MHz at 30 pF from 2.7 V), so there `high` is as slow as `low`
and `very_high` is `medium` (measured on PB14 of an STM32H562RG).

The class `medium`, the default, carried every exchange between two boards on
some 20 cm of flying wires, with no ground between the signals, up to 8 MHz. A
client's NSS pull holds in the alternate function (13.3.10).

**ES0565 2.18.1** bounds SCK by a RDY client's APB clock, at the least twice
it. The clock task keeps every APB at the core's rate, far above.

## On the STM32H562RG and the STM32H562VG

Two boards, each in turn the host with the other its client, SPI1 or SPI6 on
PA4..PA8. The block's findings are the version's page, measured here. The
chip's:

- **Alone**, every frame reading MISO's pull: 200 polled runs on SPI1 (4, 8,
  12, 16 and 32 bits) and on SPI2 (PB13 to PB15, SCK clamped to 2 MHz by
  PB13's 3 MHz, the UCPD's pull-downs released), 160 on SPI6 and on SPI4 (port
  E, the STM32H562VG alone; 4, 8, 12 and 16 bits), four modes, five rates down
  to the bypass, 32 MHz.
- **Between the boards**: SPI1 and SPI6 hosts against SPI1 and SPI6 clients,
  four modes, 8 and 16 bits, polled and on the engines, 64 frames at /8: every
  frame both ways; 256 frames at /32, /16, /8 and /4, exact.
- **per_ck moved to the CSI**: both `init()`s on the HSI answer false.
- **The hosts on PLL outputs**: SPI1 on PLL2's P (80 MHz) and SPI6 on PLL3's Q
  (40 MHz), 32 exchanges of 32 exact at both ends at 2.5 MHz, every one of
  twenty runs; 256 frames at 5 MHz exact. SCK at kernel / 256 timed by the far
  chip, the mean of 960 half periods in its own cycles: 399.98 to 400.09
  against 400.00 for SPI1 (17 to 235 ppm), 799.96 to 800.02 against 800.00 for
  SPI6 (7 to 47 ppm).
- **The HSI**: the STM32H562RG's runs 0.26 to 0.34 % fast (its /256 frame
  15 946 to 15 958 cycles for 16 000), the STM32H562VG's within 0.1 % of
  nominal; DS14258 table 45 bounds it at 1.6 % (the calibration's 0.47 %, 1 %
  over TJ -20..105 C, 0.12 % over VDD).

**The version's suite** runs on either board on five jumpers, SPI1 the host
and SPI2 the client on the pads of the table above, RDY from PC0 to PA8; PB0,
the D/C line, stays free, and so does PA5, on which SPI6 puts the SCK that times
one letter. Its fastest rate is 4
MHz, below PB14's 6 MHz.

## On the STM32H523CE

One instance of the smaller class, SPI4, whose pads on the LQFP48 are PA0 (the
board's key), PB7 and PA8.

**The select's setup** (`test_stm32h5_wait`, SPI1 on free pads, twenty runs, no
failure). Under a crystal's fall staged inside a setup of 250 us, from 250 MHz
and from the bare crystal's 8 MHz, both to the HSI's 32 MHz, the select stood
low 10 to 13 periods of the 32.768 kHz LSE before SCK's first rise (250 us are
at least 7 whole ones), and after the fall the wait ran again in full: 8206 to
8234 core cycles, where 250 us at 32 MHz are 8000. With SysTick stopped
`start()` answered `spi_rejected` inside the call, the select never fell, SCK
never rose and the receive buffer kept its bytes; the same request with SysTick
running ended `spi_ok` on one fall and eight rises.

### The STM32H523CE against an STM32G0B1CB

The board's partner, on 11 cm of wire: its SPI1 (PB3 SCK, PB4 MISO, PB5 MOSI,
PA15 NSS at AF0, PA8 the D/C line) running the STM32G0's `spi_peer`. Every
exchange was exact in twenty runs of twenty with the H523 the host, judged up
to 4 MHz; 8 MHz runs too. The ceiling on this wiring is 10 MHz, the lower of
what the G0's data sheet promises its client and what the pads that drive the
wire are rated to, at some 25 pF, a load estimated and not measured: the client
is specified to 32 MHz in full duplex (DS13560 table 76, at OSPEEDR 11), 28.5
MHz with its 14 ns tv(SO) and this host's 3.5 ns tsu(MI) (1 / (2 x 17.5 ns)),
but its MISO answers at `medium`, which that table does not characterize, and
DS13560 table 58 rates that class 10 MHz at 50 pF; this host's SCK and MOSI at
`medium` reach 50 MHz at 30 pF (DS14540 table 61). The STM32G0's SPI has no RDY
output and no under-run register (RM0444 ch. 35), so neither is measured on
this chip.

The partner stamps the select and SCK with a timer's capture channels, one
count of its 64 MHz core (15.6 ns), scaled by its core's rate read against its
32.768 kHz crystal. In its cycles: MSSI 0, 4 and 9 put 63 to 64, 318 to 319 and
636 to 638 before the first edge (4 and 9 periods of 64 over the first), MIDI
0, 3 and 7 a gap of 31 to 32, 222 to 224 and 477 to 479, SSOM three rises
among four frames; the last SCK pulse after the host's end is a whole half
period (252 of 252); `frame_gap` 7 adds its seven periods (478 against 32); a
command phase keeps D/C low through four frames and high through sixty, in the
four modes, polled and on the engines. SPI1 on PLL2's P runs its SCK within 0
to 234 ppm of the nominal over thirty runs, against a bound of 1038: the two
crystals, 50 ppm each; the G0's conversion of its counts, a fixed 0.47 us
([the STM32G0 clock page](../stm32g0/clock.md), "Its error, measured") over at
least 1638.4 us, so 287 ppm; and one count over a frame's fifteen half periods
of 102.4 counts, 651 ppm.

## Not covered yet

The driver's own gaps are on the version's page
([../st/spi_v5.md](../st/spi_v5.md), "Not covered yet"). This family's:

**Driver gaps:**

- **AUDIOCLK and per_ck on another root** as kernel clocks: AUDIOCLK is a pad
  no board here drives, and per_ck is a selector shared with other blocks;
  born with a user of each.
- **ES0565 2.18.1 is not checked nor staged**: the failure needs a client
  whose APB clock is under half the SCK, and the clock task keeps every bus at
  the core's rate.
- **the H503 and the H5Ex/H5Fx** are refused by name (manuals not read); the
  pads of packages other than the LQFP48, LQFP64 and LQFP100 are checked for
  bonding by the port alone.

**Implemented but not bench-verified:**

- **the version's suite on the STM32H523**: it passes on the STM32H562RGT6.
- **DRDS** on the H543 and the H553: no such board.
- SPI5 (compiled on every header that has it, no SCK bonded on the bench
  packages); SPI2, SPI3 and SPI4 against another end.
- **the 16-bit class, RDY and the under-run on the STM32H523**: its figures
  above are SPI1's alone, and its partner has neither of the last two.
- A host on the bus clock under a dynamic clock: compiled for the STM32H5, run
  on the block's model alone. A host on the HSI and one on PLL2's Q are carried
  through four rates by `test_stm32h5_clock` letter c, no transfer in flight.
  An idle host's first request after a Stop is measured on PLL3's P with no new
  `init()` (`test_stm32h5_pll` letter g).
