# The flexible memory controller, versions 1 and 2 of ST's block

This document is for a programmer whose board carries memory outside the
chip - an SDRAM for a frame buffer, an asynchronous SRAM, a NOR flash - and
who wants it reached by a plain load or store. The controller adds address
space rather than driving a wire: once a bank is brought up, a window of the
address map is that memory. A program includes its family's `fmc.hpp` and
writes `FmcSdram<1|2>`, one SDRAM bank, whose `initialize()` is the whole
power-up sequence as one function; `FmcSram<n>` and `FmcNor<n>`, the static
memories; `Fmc`, the block they share. On a part without the block none of
them compiles.

The smallest use, the first block of "How to use it" below, an SDRAM on bank
2 brought up before anything else runs:

```cpp
using Sdram = brio::FmcSdram<2>;                      // SDNE1, 0xD0000000

constexpr brio::SdramConfig geometry{
    .columns = brio::SdramColumns::eight, .rows = brio::SdramRows::twelve,
    .width = brio::SdramWidth::bits16,
    .internal_banks = brio::SdramInternalBanks::four,
    .cas = brio::SdramCas::three, .clock = brio::SdramClock::hclk_div2,
    .read_burst = true};
constexpr brio::SdramTiming timing{.load_mode_to_active = 2, .exit_self_refresh = 7,
                                   .self_refresh = 4, .row_cycle = 6,
                                   .write_recovery = 2, .row_precharge = 2,
                                   .row_to_column = 2};

constexpr uint32_t sdclk = brio::sdram_clock_hz(SysClock::hz, geometry.clock);
constexpr uint32_t count = brio::sdram_refresh_count(sdclk, 64'000, 4096);

board_claim_sdram_pads();                             // AF12, very high speed
const bool up = Sdram::initialize(clock, geometry, timing,
    {.power_up_us = 100, .refresh_cycles = 8,
     .mode_register = brio::sdram_mode_register(brio::SdramCas::three),
     .refresh_count = static_cast<uint16_t>(count)});
```

Line by line: `Sdram` names bank 2, the device on the SDNE1 chip select
whose window starts at 0xD000 0000; `geometry` is the device's data
sheet in the controller's words (8 column bits, 12 row bits, 16 bits
wide, four internal banks, CAS latency 3) plus how the controller runs
it (the memory clock at HCLK/2, the read FIFO on); `timing` is the
device's seven delays in memory clock cycles; `sdclk` and `count` are
compile-time arithmetic, the memory clock from the clock task's rate
and the refresh counter for 4096 rows every 64 ms (`SysClock` is the
program's clock task); `board_claim_sdram_pads()` stands
for the program's own function that hands every pad of the block to it,
at the part's alternate function, since which pads a
board wires is its schematic and not a register fact; `initialize()`
runs the power-up sequence (the clock tag is the core clock, read for
the power-up delay alone) and answers whether every step was taken.

What decides correctness even there. Nothing may touch the window
until `up` is true: a read of an SDRAM bank whose sequence has not run
hangs the core with no fault (ES0206 2.3.3), and `at<T>()` hands out the
pointer without checking, so the check is the caller's. The pads go
first, because a command issued into pads that are still GPIO inputs
reaches nothing. The rates are the clock task's: `count` is computed
from `SysClock::hz` and not read from the hardware, so a bring-up run
while the core still runs at its 16 MHz reset rate clocks the memory at
8 MHz and refreshes the 4096 rows about every 0.7 s instead of every
64 ms, and nothing refuses it (derived from 37.7.5's formula; a
program brings its clock up first). The memory is reached through
`volatile` pointers, and a CPU read of FMC-held data with interrupts
live is what ES0206 2.3.5 warns about ("What the silicon does" below).
`initialize()` itself spins: the power-up delay on a cycle count, and
each command's wait for the controller's BUSY bit, bounded at 100 000
polls, so a stopped controller is a false answer and not a hang; it
masks no interrupt.

The rest of this page, in order: the documents of record; the two versions;
what the silicon does; the types and verbs; how to use it; what it costs;
the suite that tests it; and what is not covered. What a family decides
around the block - which parts have it, the windows, the pads - and what was
measured on its boards is on its own page: [STM32F4](../stm32f4/fmc.md).

## Documents of record

RM0090 Rev 22 chapter 37 (STM32F427/F437 and STM32F429/F439), version 1,
whose section numbers this page uses; RM0386 Rev 6 chapter 12
(STM32F469/F479) and RM0390 Rev 6 chapter 11 (STM32F446), version 2. Errata:
ES0206 Rev 24 2.3.1 to 2.3.15 for version 1; ES0321 Rev 14 and ES0298 Rev 8,
2.3.1 to 2.3.4 in each, for version 2.

Code: `brio/st/fmc_v1.hpp` over the two descriptions
`brio/st/regs/fmc_v1.hpp` and `brio/st/regs/fmc_v2.hpp`.

## The two versions

One driver serves both, because the four static banks and the SDRAM
controller are the same, register for register. What differs:

| | Version 1 | Version 2 |
|---|---|---|
| NAND banks | 2 and 3 | 3 |
| PC Card | bank 4 | none |
| BCR's WRAPMOD (bit 10) | yes, and it does nothing (37.5.6) | reserved: `wrapped_burst` is refused |
| BCR1's WFDIS (bit 21), the write FIFO's off switch | reserved | yes; no verb (below) |
| auto-refresh cycles in one command | 1 to 15 | 1 to 16; the driver takes 15 |

## What the silicon does

**The address decoder is live before the memory is.** The banks are windows of the
address map (37.4): four static ones of 64 MB with a chip select each, the
NAND flash's, the PC Card's, and two of 256 MB for SDRAMs. The AHB has no way to say "there is
nothing there": an access to a bank that is enabled but has no working
memory behind it completes with whatever the data pads read. Worse,
**a read of an SDRAM bank whose controller has not run its
initialization sequence hangs the machine with no fault** (ES0206
2.3.3) - not a bus error, not a hard fault, a stopped core. That single
fact shapes the driver: `initialize()` is one verb that runs the whole
of 37.7.3 or answers false, and nothing hands out a pointer before it.

**What the controller does raise an AHB error for** (37.3): a read or
write of a bank that is not enabled, of a NOR bank with FACCEN clear, of
a PC Card with the presence pin low, a write to a write-protected SDRAM
bank, and an access past the SDRAM device into the reserved part of its
256 MB window. On the CPU that error is a hard fault; on a DMA it is a
transfer error that disables the stream.

**The static and dynamic halves cannot be used together.** ES0206 2.3.7:
put the SDRAM in self-refresh before touching a static bank and issue a
Normal command on the way back. There is no code answer to this - it is
a program-wide ordering.

**Three errata bracket the SDRAM read FIFO.** 2.3.4 says enable it
(`SDCR1.RBURST`): with the FIFO off, a 16- or 8-bit CPU burst read that
crosses a row boundary and is interrupted reads the next row wrong.
2.3.15 says the FIFO ON can serve a stale line when an interrupted
burst read of one internal bank is followed by a read of another, and
offers three workarounds (turn the FIFO off, precharge all before the
second read, or do a dummy write). 2.3.5 is the broadest: with the FMC
holding stack, heap or variable data, an interrupt taken during a CPU
read may corrupt the read or fault, and reads by any master other than
the CPU are not affected - so "read the FMC with DMA" is one of its two
workarounds and "mask interrupts around the read" the other. The
driver's default is the FIFO ON, because 2.3.4 has no other workaround
while 2.3.15 has three.

**The SDRAM clock is made here, not by the RCC.** `SDCR1.SDCLK` divides
HCLK by two or three for both banks, so a program that changes HCLK
changes the memory clock and every one of the seven SDTR delays under
it. The driver is deliberately not a `ClockUser`: committing those delays
means re-running the initialization sequence (37.7.5, SDCLK: "In this case
the SDRAM must be re-initialized"), which is a program-wide decision and not
a switch - so `initialize()` refuses a `DynamicClock` at compile time.

**Fields that are not per bank, though the register pair suggests they
are.** SDCLK, RBURST and RPIPE live in SDCR1 for both banks (SDCR2's
copies are read-only or don't-care); TRP and TRC live in SDTR1 for both.
The driver writes them into bank 1's register whichever bank was asked,
so a two-device board states the slowest device's value and gets it.

**The refresh rate is arithmetic, not a mode.** `SDRTR.COUNT` is the
number of memory clock cycles between auto-refresh requests, and 37.7.5
gives it as `(refresh period / rows) x memory clock - 20`; the twenty
cycles are the margin for a request that lands on an accepted read. The
field is 13 bits, must be at least 41, and one further value is
forbidden: `TWR + TRP + TRC + TRCD + 4`.

**37.7.5's "if the value programmed in the register is 0, no refresh is
carried out" is not what the STM32F429 does** ([measured](../stm32f4/fmc.md)): a store
of 0 into COUNT reads back as 40 and the timer keeps running at that
rate, and so does a store of any other value under the floor. The
driver refuses anything below 41 so that no program is built on the
sentence.

**Nor does `SDCR1.SDCLK = 00` stop the memory clock** ([measured](../stm32f4/fmc.md)).
37.7.5 calls the code "SDCLK clock disabled", the field reads back
cleared, and FMC_SDCLK's own pad goes on toggling - so the refresh
timer, which is decremented by that clock, goes on counting too. The
field's real purpose is the one the same paragraph gives it: park the
clock while the divider or HCLK changes, which is what `memory_clock()`
is for (with the PALL 37.7.5 asks for in front of it, and the whole
initialization sequence as the way back). **The one thing that leaves
this device unclocked and unrefreshed is the block's own reset**,
`Fmc::reset()` - after which the sequence has to run again before a
single load or store, and after which the device's own charge is what
keeps the contents (seconds, as measured there).

**Clearing the refresh error restarts the refresh timer.** `SDRTR.CRE`
is write-only and shares its register with COUNT, so the only way to
clear `SDSR.RE` is to store SDRTR back - and "as soon as the FMC_SDRTR
register is programmed, the timer starts counting" (37.7.5). A program
that clears the flag often postpones a refresh each time.

**The low-power modes are left by an access, not only by a command.**
37.7.4: in self-refresh the device keeps itself alive with no clock; in
power-down the controller keeps refreshing it, leaving and re-entering
the mode for each refresh. In both, the first access to the bank makes
the controller issue the exit sequence, and the device stays in normal
mode afterwards.

**The write FIFO stays on.** Version 2's BCR1 has WFDIS, which disables the
write FIFO the whole controller shares (RM0386 12.6.6). A read taken in a
one-cycle window after a write returns corrupt data when it is set (ES0321
2.3.4, ES0298 2.3.4), its reset value is "enabled", and the driver has no
verb for it.

**With two SDRAMs the manual wants commands sent to both.** RM0386 12.8.5
adds to version 2's text that, with both banks in use, a PALL or an
auto-refresh command goes to both at once "otherwise the command is
ignored". `both_banks` sends every command of `initialize()` so.
`memory_clock()` sends its PALL to one bank: there a program sends one to
both, `command(SdramCommand::precharge_all, 1, 0, true)`, ahead of it.

**Two registers have reserved bits that reset to 1**: BCR's bit 7 and BWTR's
bits 27 to 20, which "must be kept at reset value" (37.5.6). The driver's
stores keep them.

## Types and verbs

**`Fmc`** - the block. What this part has (`static_banks`,
`sdram_banks`, `nand_banks`, `has_pc_card`), the one interrupt line every half
shares (`irq_line`), the clock gate every other verb of the file opens
(`clock`) and the reset line that puts every bank back (`reset`, which
is also the only thing that stops the memory clock), the
six windows as constants (`static_window`, `sdram_window`,
`nand_window`, `pc_card_window`), and `spin_at_least` - the cycle
counter the power-up delay is spun on, so the memory can be brought up
before SysTick exists.

**`SdramConfig`** - the geometry and the reading discipline, one field
per SDCRx field: `columns` (8..11 bits), `rows` (11..13), `width` (8,
16 or 32), `internal_banks` (two or four), `cas` (1, 2 or 3 - the
enumerator's value IS the cycle count, because code 0 is reserved),
`write_protect`; then the three that go to SDCR1 whichever bank asks -
`clock` (off, HCLK/2, HCLK/3), `read_burst` (the six-line read FIFO;
default on, ES0206 2.3.4) and `read_pipe` (0, 1 or 2 HCLK).

**`SdramTiming`** - the seven delays IN MEMORY CLOCK CYCLES as a human
counts them, 1..16: `load_mode_to_active` (TMRD), `exit_self_refresh`
(TXSR), `self_refresh` (TRAS), `row_cycle` (TRC, SDTR1's),
`write_recovery` (TWR), `row_precharge` (TRP, SDTR1's),
`row_to_column` (TRCD). The register holds one less than each.

**`SdramInit`** - what the power-up sequence needs beyond those:
`power_up_us` (the delay of step 4), `refresh_cycles` (1..15 consecutive
auto-refreshes), `mode_register` (the DEVICE's word, carried in MRD),
`refresh_count` (SDRTR.COUNT, 0 to leave the timer alone) and
`both_banks` (every command issued to CTB1 and CTB2 at once, for a
two-device board).

**The arithmetic, as free constexpr functions**: `sdram_capacity_bytes`
(rows x columns x internal banks x width), `sdram_clock_hz` (HCLK over
the divider), `sdram_refresh_count` (37.7.5's formula, in 64 bits
because a 64 ms period times 90 MHz does not fit in 32),
`sdram_refresh_count_valid`, `sdram_forbidden_count`,
`sdram_mode_register` (the JEDEC SDR word: burst length, burst type, CAS
latency, single-location writes), and `sdram_config_valid` /
`sdram_timing_valid` / `sdram_init_valid`, which spell every reserved
code and both of TWR's inequalities.

**`FmcSdram<1|2>`** - one bank. `base` and `at<T>(offset)` for the
window; `configure` and `timing` for the two registers; `command` for
one SDCMR store bracketed by the BUSY waits it needs, with
`self_refresh`, `power_down` and `normal` as its named cases; `state`
for SDSR's per-bank field and `busy`/`wait_ready` for the flag they all
share; `write_protect`; `memory_clock` (SDCR1.SDCLK for both banks, with the
PALL before it); `refresh_rate` (with or without the timings, so
the forbidden value can be checked), `refresh_interrupt`,
`refresh_error`, `clear_refresh_error` and `refresh_isr` (the ISR body,
which answers whether the error was this interrupt's cause); and
`initialize`, the whole of 37.7.3 as one verb taking the core clock for
its power-up delay - and the way back from `Fmc::reset()` as well as the
way up from a cold block.

**`StaticConfig` / `StaticTiming`** - every field of BCRx, BTRx and
BWTRx: the memory type, the width, multiplexing, FACCEN, WREN, the two
burst enables, the wait signal's enable, timing and polarity, the
asynchronous wait, WRAPMOD where the part has it, the extended mode, the
CRAM page size and the continuous clock; and ADDSET, ADDHLD, DATAST,
BUSTURN, CLKDIV (2..16 HCLK), DATLAT (2..17 FMC_CLK) and ACCMOD. The
DEFAULTS ARE ERRATA WORKAROUNDS where there is one: the wait signal
enabled and active high (ES0206 2.3.2 and 2.3.9), the bus turnaround
nonzero (2.3.12).

**`FmcNorPsram<1..4>`** - one sub-bank of FMC bank 1: `configure`
(which leaves the bank DISABLED, so a window never answers before its
timings are written), `timing`, `write_timing`, `enable` / `disable` /
`enabled`, the three register read-backs, and `at<T>`.

**`FmcSram<n>` and `FmcNor<n>`** - the two tasks over it. `FmcSram::init`
takes a width and a timing (or two, for the extended mode) and pins the
memory type; `FmcNor` adds `init_multiplexed` and `init_burst` for the
two other shapes a NOR of this size is wired in. Both `release()` by
clearing MBKEN alone - the description and the timings stay, so a bank
re-enabled is the same bank; `Fmc::reset()` is what wipes the block.

**The NAND and PC Card halves have no verbs**: `Fmc::nand_banks`,
`Fmc::has_pc_card` and the two window constants are all this driver says
about them (see "Not covered yet").

## How to use it

An SDRAM brought up before anything else runs - the pads first, because
a command issued into pads that are still GPIO inputs reaches nothing:

```cpp
using Sdram = brio::FmcSdram<2>;                      // SDNE1, 0xD0000000

constexpr brio::SdramConfig geometry{
    .columns = brio::SdramColumns::eight, .rows = brio::SdramRows::twelve,
    .width = brio::SdramWidth::bits16,
    .internal_banks = brio::SdramInternalBanks::four,
    .cas = brio::SdramCas::three, .clock = brio::SdramClock::hclk_div2,
    .read_burst = true};
constexpr brio::SdramTiming timing{.load_mode_to_active = 2, .exit_self_refresh = 7,
                                   .self_refresh = 4, .row_cycle = 6,
                                   .write_recovery = 2, .row_precharge = 2,
                                   .row_to_column = 2};

constexpr uint32_t sdclk = brio::sdram_clock_hz(SysClock::hz, geometry.clock);
constexpr uint32_t count = brio::sdram_refresh_count(sdclk, 64'000, 4096);

board_claim_sdram_pads();                             // AF12, very high speed
const bool up = Sdram::initialize(clock, geometry, timing,
    {.power_up_us = 100, .refresh_cycles = 8,
     .mode_register = brio::sdram_mode_register(brio::SdramCas::three),
     .refresh_count = static_cast<uint16_t>(count)});
```

The memory as memory, once `up` is true - and not one instruction
before:

```cpp
volatile uint16_t* pixels = Sdram::at<uint16_t>(0);
pixels[y * width + x] = colour;
```

Two devices brought up together, which is what `both_banks` is for
(every command reaches CTB1 and CTB2, and the shared fields are stated
with the slower device's values):

```cpp
(void)brio::FmcSdram<1>::configure(geometry);         // bank 1's own fields; the rest is
(void)brio::FmcSdram<1>::timing(slowest_timing);      // bank 2's to write, for both
(void)brio::FmcSdram<2>::initialize(clock, geometry, slowest_timing,
    {.mode_register = brio::sdram_mode_register(geometry.cas),
     .refresh_count = count, .both_banks = true});
```

The device asleep and awake again, with its contents:

```cpp
(void)Sdram::self_refresh();                          // the device keeps itself alive
...
(void)Sdram::normal();                                // or just read it: an access exits too
```

The memory clock's field cleared - what 37.7.5 asks for before the
divider or HCLK changes, with the PALL in front of it and the whole
sequence as the way back:

```cpp
(void)Sdram::memory_clock(brio::SdramClock::off);     // PALL, then SDCLK = 00
...
(void)Sdram::initialize(clock, geometry, timing, boot);   // the way back is the sequence
```

The refresh error reported instead of watched for:

```cpp
Sdram::refresh_interrupt(true);
brio::Fmc::enable_interrupt();
extern "C" void FMC_IRQHandler() { if (Sdram::refresh_isr()) { ++missed_refreshes; } }
```

An asynchronous SRAM on the second static sub-bank, with the extended
mode giving writes their own timings:

```cpp
using Ram = brio::FmcSram<2>;                         // FMC_NE2, 0x64000000
constexpr brio::StaticTiming reads{.address_setup = 3, .address_hold = 2,
                                   .data_phase = 6, .bus_turnaround = 1};
constexpr brio::StaticTiming writes{.address_setup = 1, .address_hold = 1,
                                    .data_phase = 3, .bus_turnaround = 1};
if (Ram::init(brio::StaticWidth::bits16, reads, writes)) {
    volatile uint16_t* cells = Ram::at<uint16_t>(0);
}
```

## What it costs

The memory's accesses are the program's own loads and stores, and the
driver is not on their path: `at<T>()` is an address known when the program
is compiled. `initialize()` takes the power-up delay it is asked to spin and
some fifty microseconds more; the other verbs are a register access or a
command, with a bounded wait for BUSY on each side of it. `refresh_isr()` is
one load and a test when the error is not its cause. No verb masks
interrupts. What a load, a store and a copy cost is on the page of the family
they were measured on, [STM32F4](../stm32f4/fmc.md); letter o of the suite
prints them for the chip it runs on.

## The suite

`test/st/fmc_v1_suite.hpp` runs on the block's model on a PC (`ctest -R
test_st_fmc_v1`; `brio/host/sim_fmc_v1.hpp`, with a memory made of RAM behind
it, `brio/host/sim_sdram.hpp`, that holds the controller to the order and the
times of its data sheet) and on a board that carries an SDRAM
(`test_st_fmc_v1` of the family). It writes over the whole memory. Neither
version has run on silicon under this suite yet.

| Letter | What it judges |
|---|---|
| a | the gate closed and every register at the description's reset value when the program starts; the same after `Fmc::reset()`; a verb that finds the gate closed opens it |
| b | each refusal, and that none writes a register |
| c | SDCR, SDTR and SDRTR for every member of a configuration, the shared fields in bank 1's registers, the other bank left alone |
| d | `initialize()`, over a cold memory and over a running one; the same sequence command by command, with the time of each printed; a verb begun while a command written by hand still runs |
| e | the data lines, the address lines, the byte lanes, a checkerboard |
| f | the array written and read in words, half-words and bytes |
| g | the contents after longer than the cells hold alone, and no refresh error |
| h | that COUNT sets the rate: with 41 cycles between refreshes a loop of loads slows down |
| i | the refresh error, if fifteen refreshes in one command raise it: the interrupt taken, the flag cleared, the count kept; what a count of 0 reads back as is printed |
| j | TRP and TRCD, measured as cycles of the memory clock, at HCLK/2 and HCLK/3 |
| k | self-refresh and power-down: the mode in SDSR, the contents, the ways out by command and by access |
| l | the memory clock on its pad, running and with the block in reset; the contents across both; the other divisor |
| m | a block moved through the window by another bus master |
| n | the four static banks' registers, member by member, and the two tasks over them, a refused one leaving its bank off |
| o | nothing: it prints what the memory costs the core |

What no letter judges: how much margin the seven timings have and how long the
cells hold without a refresh, which are the memory's and not the block's; the
level of SDCLK's pad with SDCLK at 0, which is printed, since the manual says
one thing and the STM32F429 was seen to do another; a write to a protected
bank, a bus error on the core.

## Not covered yet

Driver gaps:

- **The NAND flash controller (37.6) and the PC Card one**: PCR, SR, PMEM,
  PATT, PIO4 and the hardware error correction. The descriptions have the
  registers, and `Fmc::nand_banks`, `Fmc::has_pc_card` and the windows say
  what a part has.
- **BCR1's WFDIS**, declined: its reset value is the only setting the errata
  allow.
- **The extended mode register of a mobile SDRAM** (37.7.3 step 9).
- **A named place for objects in the memory**: a program reaches it through a
  pointer. An output section would need the sequence run before `.data` is
  copied, and an answer to ES0206 2.3.5.

Implemented and judged on the model alone:

- **Two SDRAMs brought up together** (`both_banks`): each of the boards has one.
- **Widths, geometries, CAS latencies and read pipes other than the boards'**:
  the registers are judged on a chip for every code, the memory behind them on
  the model for 8, 16 and 32 bits.
- **Everything of the static banks past the register write**: no board has a
  static memory, so no letter touches a static window.
