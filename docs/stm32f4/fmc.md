# External memory controller (STM32F4)

The STM32F4's flexible memory controller is versions 1 and 2 of ST's block,
and its driver and its document are the version's: **read
[../st/fmc_v1.md](../st/fmc_v1.md) first**, for what the silicon does, the
types and verbs, the examples, the errata and the suite. This page holds what
the STM32F4 decides around the block and what was measured on its boards.

A program includes `stm32f4/fmc.hpp` and writes `FmcSdram<1|2>`,
`FmcSram<1..4>`, `FmcNor<1..4>`, `FmcNorPsram<1..4>` and `Fmc`.

## Documents of record

RM0090 Rev 22 chapter 37, RM0386 Rev 6 chapter 12 and RM0390 Rev 6 chapter 11;
the errata ES0206 Rev 24, ES0321 Rev 14 and ES0298 Rev 8, section 2.3 of
each. The pads and their alternate function are in the data sheets' table 12
(DocID024030 Rev 10 for the STM32F427/F429).

Code: `stm32f4/fmc.hpp`, the family's table and the names, over
`stm32f4/device_tables.hpp`. Family fixture: `test/family_stm32f4/fmc.cpp`
and the five units that must not compile, under `brio check stm32f4`. Test
suite: the version's, built as `test_st_fmc_v1` for the STM32F429I-DISC1 and
the 32F469IDISCOVERY.

## What a part has

| Parts | Block |
|---|---|
| STM32F427/F437, STM32F429/F439 | FMC version 1: NAND banks 2 and 3, a PC Card bank |
| STM32F446, STM32F469/F479 | FMC version 2: NAND bank 3 |
| STM32F405/F415, STM32F407/F417, STM32F412 but the 48-pin part, STM32F413/F423 | the FSMC, another block: the static banks under other register names and no SDRAM controller; no driver here |
| STM32F401, STM32F410, STM32F411, the 48-pin STM32F412 | neither |

`fmc_present()` and `fsmc_present()` ask the two questions apart. The windows
are the same wherever the block is (RM0090 37.4, figure 457), and a bank the
part has not gets the address 0:

| Bank | Window |
|---|---|
| static 1 to 4 | 0x6000 0000, 0x6400 0000, 0x6800 0000, 0x6C00 0000, 64 MB each |
| NAND 2 and 3 | 0x7000 0000, 0x8000 0000 |
| PC Card | 0x9000 0000 |
| SDRAM 1 and 2 | 0xC000 0000, 0xD000 0000, 256 MB each |

The block sits on the AHB3 bus, behind its own clock gate and reset line, and
is clocked by HCLK. Its one interrupt vector is `FMC_IRQHandler`. Every signal
is at alternate function 12.

## The memories of the bench boards

- **STM32F429I-DISC1**: an IS42S16400J, 8 MB, 16 bits wide, 4096 rows by 256
  columns by four banks, on SDRAM bank 2. PB5 SDCKE1, PB6 SDNE1, PC0 SDNWE,
  PF11 SDNRAS, PG15 SDNCAS, PG8 SDCLK; address on PF0 to PF5, PF12 to PF15,
  PG0, PG1, PG4, PG5; data and byte lanes on PD0, PD1, PD8 to PD10, PD14, PD15,
  PE0, PE1, PE7 to PE15.
- **32F469IDISCOVERY**: an IS42S32400F, 16 MB, the same shape 32 bits wide, on
  SDRAM bank 1. PH2 SDCKE0 and PH3 SDNE0 in the place of the two pads of port B;
  the upper half of the data on PH8 to PH15, PI0 to PI3, PI6, PI7, PI9, PI10,
  with byte lanes on PI4 and PI5.

Both run at HCLK/2 = 90 MHz with the seven timings of the version page's
example, a CAS latency of 3 and a refresh count of 1386.

## What was measured on two boards

The figures of this section were taken with the driver in its form for the
STM32F4 alone, before the version's suite existed; the registers it writes
are the same but for the reserved bits it now keeps.

Every number below is the STM32F429I-DISC1's unless it says otherwise: a
64-Mbit SDRAM (4096 rows x 256 columns x 4 internal banks x 16 bits = 8 MB)
on bank 2, the core at 180 MHz and the memory clock at HCLK/2 = 90 MHz; the
marches are byte-exact everywhere. The same was run on the
32F469IDISCOVERY, whose 128-Mbit IS42S32400F (the same rows, columns and
internal banks, 32 bits wide, 16 MB) sits on BANK 1 at 0xC0000000 with
SDNE0/SDCKE0 on PH3/PH2 and its upper sixteen data lines on ports H and
I: thirty-two data lines walk clean, the whole 16 MB marches byte-exact
in words, halfwords (373 ms written, 885 read) and bytes (560 / 1462),
and the controller of that part has one NAND bank and no PC Card
(RM0386 12.1).

**What the block holds at reset**, read with the gate opened and nothing
else touched: the AHB3 gate itself is CLOSED; SDCR1 = SDCR2 =
0x0000 02D0 (write protected, CAS 1, no memory clock); SDTR1 = SDTR2 =
0x0FFF FFFF (every delay at its slowest); SDRTR = 0 and SDSR = 0.
BCR1 = 0x0000 30DB - **bank 1 comes up ENABLED**, as a 16-bit
multiplexed NOR - and BCR2..4 = 0x0000 30D2, disabled SRAM; every BTR
and BWTR reads 0x0FFF FFFF.

**The initialization sequence costs 147 us**, of which 100 us is the
power-up delay it is asked to spin: 26499 core cycles at 180 MHz.
Command by command, each including the BUSY wait before and after:
clock enable 180 core cycles, precharge all 158, eight auto-refreshes
250, load mode register 158, normal 153. The mode register written is
0x0230 - burst length 1, sequential, CAS 3, single-location writes.

**The refresh rate that arithmetic produces** for 64 ms over 4096 rows
at 90 MHz is COUNT = 1386: a refresh request every 15.6 us, the whole
array in 63 ms.

**Eight megabytes, three access widths, no error.** Written and read
back, whole:

| access | write | read | write rate | read rate |
|--------|-------|------|------------|-----------|
| 32-bit words | 105 ms | 252 ms | 80 MB/s | 33 MB/s |
| 16-bit halfwords | 187 ms | 443 ms | 45 MB/s | 19 MB/s |
| 8-bit bytes | 279 ms | 735 ms | 30 MB/s | 11 MB/s |

A word written and read back as two halfwords and four bytes gives
0x5678 0x1234 and 78 56 34 12: the byte lanes and the controller's own
splitting agree, little-endian throughout. A checkerboard in both
phases and a moving inversion up and then down over all 2 M words
disturb nothing.

**Every line, one at a time.** Sixteen data lines walked at one address
plus both rails; a unique word at every power-of-two byte offset from 4
to 4 M, all read back afterwards, plus the last word of the device: no
alias, no stuck bit.

**The array holds.** Written, then read back untouched after 1 s and
after 11 s with the refresh running: clean both times, with no refresh
error raised.

**A COUNT of zero does not reach SDRTR.** Stored through the resource's
own register view - the driver refuses it - `SDRTR.COUNT` reads back
**40**, and so it does after a store of 10; the value is stable across
back-to-back reads and two milliseconds later, so it is a clamp and not
a live counter, and 41 and 1386 both read back exactly. The timer
therefore keeps running at 40 memory cycles where 37.7.5 promises no
refresh at all. That is one measurement on one part, and the driver's
answer to it is a refusal rather than a claim.

**Nor does clearing SDCR1.SDCLK stop the clock**, and the pad is what
says so. FMC_SDCLK is an ordinary pad in an alternate function, so its
input buffer reads the wire; two thousand samples a few core cycles
apart see **both levels while the controller runs, both levels with
SDCR1.SDCLK cleared, and one level (low) with the block held in
RCC_AHB3RSTR**. So the field named "SDCLK clock disabled" leaves the
clock running - and with it the refresh timer, which counts on it -
while the block's own reset stops both.

**Unrefreshed, 1 MB of this device starts losing bits between 3.2 and
6.4 seconds.** With the controller held in reset for a span that doubles
from 100 ms, 1 MB written beforehand came back exact through 3.2 s and
showed exactly ONE bad word at 6.4 s: 0xD00F F9FC read 0xF57D F0D4 where
0xF575 F0D4 was written, a single bit that should have been clear. The
sequence brings the device back after the reset with everything else
intact, which is why the sweep can rewrite and try again. That is 50 to
100 times the 64 ms the refresh rate is derived from - a
room-temperature figure from one device, where a retention
specification is a worst case over the whole temperature range, so it
says nothing about what to program. What it says is that a lost refresh
costs seconds and not milliseconds, which is worth knowing when a
program decides what a Stop or a reset really loses.

**A CPU read with interrupts live was exact** over 64 KB, as was the
same read masked in 16 KB chunks - which is ES0206 2.3.5's workaround.
That is one measurement on one part and not a refutation of the
erratum.

**The refresh error could not be provoked.** At COUNT = 41, the floor of
the field - a refresh request every 456 ns against a device whose row
cycle is 6 memory cycles - a 64 KB march completed with SDSR.RE clear,
no interrupt taken and no bad word; so did 100 ms of power-down at the
same rate, where the controller has to leave the mode, precharge,
refresh and go back for every request. The flag and its vector are
implemented and stay unmeasured.

**The timing floor**, each SDTR field lowered alone with the others as
configured, each step followed by a precharge, a self-refresh round trip,
a mode-register load and a 64 KB march:

| field | in use | exact down to | what stopped the sweep |
|-------|--------|---------------|------------------------|
| TRC (row cycle) | 6 | 4 | the march fails at 3 |
| TRAS (self refresh) | 4 | 1 | the sweep's own end |
| TXSR (exit self refresh) | 7 | 1 | the sweep's own end |
| TMRD (load mode to active) | 2 | 1 | the sweep's own end |
| TRCD (row to column) | 2 | 2 | the driver refuses 1 |
| TRP (row precharge) | 2 | 2 | the driver refuses 1 |
| TWR (write recovery) | 2 | 2 | the driver refuses 1 |

Three of the seven are bounded from below by the CHAPTER and not by the
device: at TRCD = 1 or TWR = 1 the configured TRAS breaks
`TWR >= TRAS - TRCD`, and at TRP = 1 the configured TRC breaks
`TWR >= TRC - TRCD - TRP`. TRC is the one field with a measured floor,
and the configured 6 has two cycles of margin over it.

**The throughput ladder**, 4 KB copied word by word by the CPU, in core
cycles at 180 MHz:

| copy | cycles | bytes per 100 cycles |
|------|--------|----------------------|
| SRAM -> SRAM | 7252 | 56 |
| SRAM -> SDRAM | 8199 | 49 |
| SDRAM -> SRAM | 14648 | 27 |
| SDRAM -> SDRAM | 39332 | 10 |
| SRAM -> SDRAM, halfword by halfword | 12294 | 33 |

A read out of the device costs nearly twice what a write into it does -
the write posts into the controller's 16-entry write FIFO and the read
waits out the CAS latency - and a copy that uses the external bus at
both ends costs more than the two one-ended copies together. Moving the
same 4 KB in halfwords instead of words costs half as much again: the
element type is the beat.

**A DMA2 stream beats the CPU into the window and loses to it coming
out.** The same 4 KB, memory to memory, words, 4-beat memory bursts, on
a controller reset before each block: 4206 cycles in (97 bytes per 100
cycles, twice the CPU's rate) and 9660 cycles out (42 per 100, against
the CPU's 27). Byte-exact both ways. This is also the read ES0206 2.3.5
says the CPU cannot make safely.

**Self-refresh and power-down, entered and left with the data.** The
command puts SDSR.MODES2 at 1 and 2 respectively; after 200 ms in either,
a 64 KB slice comes back exact. **A single READ leaves self-refresh with
no command at all** - MODES2 reads 0 straight after it - which is 37.7.4
as written and worth knowing, because it means a stray access is enough
to wake the device.

**The static half, registers only**, with no device wired: a 16-bit SRAM
described into BCR2 = 0x7250 with BTR2 = 0x0131 0623 and its own
BWTR2 = 0x0001 0311 under the extended mode; every field decodes back,
`configure()` leaves MBKEN clear, and the four banks go back to their
reset values afterwards with the SDRAM none the wiser.

## Not covered yet

- **The FSMC** of the F405 class, the F412 and the F413/F423: another driver.
- **`SYSCFG_MEMRMP` remapping the external memory to address 0**: a boot
  decision the BOOT pins already made; `stm32f4/syscfg.hpp` reads the field and
  does not write it.
- **A linker region over the SDRAM**: no `.sdram` output section and no crt
  hook, so an application reaches the memory through a pointer and not
  through named objects. Placing data there needs a MEMORY entry and an output
  section in `ld/stm32f429zi.ld`, the initialization sequence run before
  `.data` is copied (so the crt, not `main`), and a decision about ES0206
  2.3.5, which says the CPU must not read variable data there with interrupts
  live.
- **The refresh error**, whose flag nothing had raised on a chip when the
  figures above were taken.
- **The CPU's rates with a second master on the same memory**: the display
  controller beside the accelerator is measured ([../st/ltdc_v1.md](../st/ltdc_v1.md)), the CPU
  against either is not.
- **The STM32F446's block has run nothing**: the Nucleo-F446RE carries no
  external memory.
- The driver gaps, which are the version's: [../st/fmc_v1.md](../st/fmc_v1.md).
