# The Quad-SPI memory interface, version 1 of ST's block

For a programmer whose board carries a serial flash on the Quad-SPI pads
of an STM32F4 or an STM32G4: to read its identity, erase and program it,
and read it back, either a command at a time or as plain memory in a window
of the address space. A program includes its family's `quadspi.hpp` and
writes `Quadspi`, a type with static members only, because a part carries
one interface or none; on a part with none the name does not compile. The
driver speaks the manual's language - a command of up to five phases, each
on one, two or four lines - and nothing of any device: the opcodes are the
flash data sheet's, spelled as `QspiCommand` values by the program that
talks to the flash.

The smallest use, from the "How to use it" block below: the
configuration, two of the device's commands, and a page written:

```cpp
constexpr QspiConfig cfg{
    .prescaler = qspi_prescaler_for(SysClock::hz, 133'000'000u),   // 90 MHz at 180
    .fifo_threshold = 4,
    .address_bits = qspi_address_bits(16u * 1024u * 1024u),        // 24
    .cs_high_cycles = qspi_cs_high_cycles_for(90'000'000u, 50u)};  // 5

constexpr QspiCommand write_enable{.instruction = 0x06};
constexpr QspiCommand page_program{.instruction = 0x02, .address_lines = QspiLines::one,
                                   .data_lines = QspiLines::one};

// the six pads in their alternate functions first (the board's), then:
Quadspi::init<cfg>();
(void)Quadspi::command(write_enable);
(void)Quadspi::write(page_program, 0x1000, data, 256);
```

Line by line: `cfg` is the block's configuration, computed when the
program is compiled - the clock divisor that keeps the flash's 133 MHz
ceiling at the core's rate (`SysClock::hz`), the
FIFO threshold, the flash's size as a number of address bits, and the
chip-select high time the device wants (50 ns) as cycles of the clock in
force; `write_enable` is the device's WRITE ENABLE, an instruction alone
on one line, and `page_program` its PAGE PROGRAM, with a one-line
address and one-line data; `init<cfg>()` opens the block's clock, writes
the configuration and enables it (a configuration outside the fields
does not compile); `command()` sends a command with no data phase and
waits for it; `write()` sends one with 256 bytes from `data` and waits
until the last has left. Each verb answers a `QspiStatus`: `ok`,
`refused` with nothing written, `error` for a transfer error, `timeout`
for a wait that ran out, the failed command aborted so the block is at
rest. A verb called before `init()` is refused, the block being
disabled.

What decides correctness even there. The pads are the program's: `init()`
hands no pad to the block, so the six of the board's wiring are put in
their alternate function first ([gpio_v2.md](gpio_v2.md)); nothing checks
that they are. The configuration states the device: `address_bits` is
the flash's size, and an access past it raises a transfer error (a load
past it from the window is a bus error). The prescaler is a number fixed
when the program is compiled, and the block divides whatever HCLK runs
by it, so the device's ceiling holds only at the rate it was computed
for - `SysClock::hz`, the rate the program really runs at once the clock
task's `init()` has run. Every verb waits, with a bound
(`Quadspi::default_spins`, 40 million polls, generous because a status
poll for an erase is the device's hundreds of milliseconds); none masks
interrupts, and the caller's buffer is read or written inside the call
and is the caller's again when it returns. The device's own sequence is
the program's too: the block knows nothing of WRITE ENABLE, and a
write's completion here is the block's, not the flash's - the device's
busy bit is what `poll()` waits for afterwards (the "How to use it"
block). And
a program that arms the block's interrupt does not also wait on the
flags the handler clears: the blocking verbs complete on BUSY falling for
that reason ("What the silicon does" below).

The rest of this page, in order: the documents of record; what the
silicon does; the types and verbs; how to use it, with the status poll and
the window; what it costs; the suite that tests it; what was measured
against a real flash; and what is not covered. What each family decides
around the block - which parts have it, the interrupt, the window, the
pads - is on its own page: [STM32F4](../stm32f4/quadspi.md),
[STM32G4](../stm32g4/quadspi.md).

## Documents of record

RM0386 Rev 6 chapter 13 (STM32F469/F479), whose section numbers this page
uses; RM0390 Rev 6 chapter 12 (STM32F446) and RM0440 Rev 9 chapter 20
(STM32G4) are the same text under their own chapter numbers, but for the
FIFO: 32 bytes with a threshold field of five bits on the STM32F4, 16 bytes
and four bits on the STM32G4. Errata: ES0321 Rev 14 2.4.1 to 2.4.5 and
ES0298 Rev 8 2.4.1 to 2.4.5. For the flash the measurements below were
taken on, Micron's MT25QL128ABA data sheet Rev. K.

Code: `brio/st/quadspi_v1.hpp` over the two descriptions
`brio/st/regs/quadspi_v1.hpp` (32 bytes) and
`brio/st/regs/quadspi_v1_g4.hpp` (16).

## What the silicon does

**A command engine in front of a serial flash, with three faces.** Every
command is up to five phases - an instruction, an address of one to four
bytes, one to four alternate bytes, a run of up to 31 dummy cycles, and
the data - and each phase goes out on one, two or four lines or is
skipped, so that one block speaks single-SPI to a status register and
quad-SPI to the array in the same breath (13.3.3, 13.3.4). What differs
between the three functional modes (13.3.11) is who moves the data: in
indirect mode the program writes the registers and pumps a FIFO (32 bytes
on the STM32F4, 16 on the STM32G4) through the data register, a byte, a
halfword or a word at a time; in automatic status-polling mode the block repeats a read of up to four
bytes every N clocks on its own, masks the answer and raises SMF when
the masked bits match, ANDed or ORed, stopping there if APMS is set; in
memory-mapped mode every load from the block's window becomes the
programmed read command, the FIFO turns into a prefetch buffer, and the
flash is memory to the Cortex and to a DMA alike - reads only, and a bus
error for a load outside the flash's size or with the block disabled.

**A command starts on the last register it needs.** 13.3.5's rule, and
the one that shapes every verb: the write to CCR starts a command that
has no address and no data to give, the write to AR starts one that has
an address and nothing to send, the first write to DR starts one that
has data to send. ABR never starts anything, so the alternate bytes go
in first; DLR is the length and goes in before CCR. A consequence the
bench found the hard way: writing AR is not an idle store. Under an
indirect read command a write to AR is a read at that address, and
while BUSY stands a write to AR is ignored (13.5.7) - which is why the
errata's "clear AR before memory-mapped mode" is done here behind an
abort (below).

**The clock is HCLK divided.** CLK = HCLK / (PRESCALER + 1) (13.5.1), an
odd divisor leaving the clock low one cycle longer than high, and the
device's ceiling is met by the divisor a program chooses knowing HCLK:
at 180 MHz the MT25QL128's 133 MHz wants PRESCALER 1 (90 MHz) for every
command but READ 03h, whose own ceiling of 54 MHz wants PRESCALER 3
(45 MHz). SSHIFT samples half a cycle later for a slow board, and must
be clear in DDR mode. DDR itself needs a divisor of two or more.

**The flash's size is part of the contract.** FSIZE + 1 is the number of
address bits (13.3.8); an indirect access at or across that size raises
TEF as soon as it is triggered (13.3.13), and a memory-mapped one is a
bus error to whoever made it. CSHT + 1 is the least number of cycles NCS
stays high between commands, a device parameter in disguise (the
MT25QL128 wants 50 ns after a non-read command, five cycles at 90 MHz).
CKMODE says whether CLK idles low or high.

**BUSY means a different thing per mode** (13.3.14): done and the FIFO
empty in indirect mode; up between the periodic reads of status polling
until a match with APMS or an abort; up from the first memory-mapped
access, prefetching with NCS low, until an abort or a timeout. ABORT is
the one way down that works everywhere, and it flushes the FIFO and sets
TCF. The FIFO, in indirect read mode, fills and then the block stops the
clock until the program reads (13.3.5) - measured on the STM32F469: a
64-byte read left alone parks at FLEVEL 32 with BUSY up and TCF down, and
reading 32 bytes lets the other 32 in.

**Five errata, the same on the two sheets read (ES0321 Rev 14 for the
STM32F469, ES0298 Rev 8 for the STM32F446), four of them code.** The
STM32G4's sheet was not read; what the five ask for is done on every chip.
- *2.4.2, first nibble of data not written after dummy phase*: an
  indirect write with dummy cycles loses its first nibble. `write()`
  refuses a command with dummy cycles; a device that wants latency
  before the data of a write gets it as alternate bytes, the sheet's own
  workaround.
- *2.4.3, wrong data from memory-mapped read after an indirect mode
  operation* when AR's two low bits are both set on entry. `map()` clears
  AR first, and the order of its stores is what makes that safe. A store to
  AR is ignored while BUSY is up or CCR says memory-mapped (13.5.7), and
  it starts whatever command with an address and no data CCR still holds
  (13.3.5) - behind an erase that ended in an error, the same erase at
  address 0. So `map()` aborts, puts the window's own command in CCR in
  indirect write mode, where only a store to DR would start it, clears AR,
  which is the sheet's measure for that mode, and then writes the
  memory-mapped word. The abort ahead of the clear is needed: staged on the
  STM32F469 with AR = 3 and a read still stalled in the FIFO, a clear with no
  abort before it left AR at 3.
- *2.4.4, memory-mapped read operations may fail when timeout counter is
  enabled*: TCEN is never set - `QspiConfig` has no timeout option - and
  NCS is raised by `unmap()`'s abort, the sheet's workaround.
- *2.4.1, extra data written in the FIFO at the end of a read transfer*
  (quad, DDR, PRESCALER 1): once it has its bytes `read()` takes out and
  drops whatever else the FIFO holds until BUSY falls. BUSY waits for an
  empty FIFO, so a wait that left the extra byte there would not end.
- *2.4.5, memory-mapped access in indirect mode clearing QUADSPI_AR*: a
  load a program makes from the window while the block is in indirect
  mode; no code covers it, `window()` is handed out by `map()`, and the
  verbs write AR right before every command they start.

**The poller and the handler must not want the same flag.** TCF is what
an interrupt handler reports and clears; a blocking verb that waited for
TCF would be robbed by that handler and time out - measured: with TCIE
armed over a 16-byte read, the wait ran out, the abort of the failure
path set TCF anew, and the vector was entered twice for one read. The
blocking verbs therefore complete on BUSY falling, and `isr()` clears
the four flags it reports. TEF has no such way out: a verb can only learn
of the error from the flag, so a program that arms `transfer_error` starts
no blocking verb with it armed, or that verb's error may end as a
time-out, after the whole of its bound.

**A read runs until the FIFO is full, a write until it is empty.** Then CLK
stays low until the program serves the FIFO, NCS low all the while
(13.3.15): a slow program makes a command longer and loses nothing. The
driver never leans on the other stall there is, a store into a full FIFO or
a load from an empty one, which holds the bus and with it the core.

## Types and verbs

- `QspiLines` (`none`, `one`, `two`, `four`) and `QspiWidth` (`bits8`,
  `bits16`, `bits24`, `bits32`): the codes of IMODE/ADMODE/ABMODE/DMODE
  and of ADSIZE/ABSIZE (13.5.6).
- `QspiCommand`: one command as the chapter draws it - `instruction` and
  `instruction_lines`, `address_lines` and `address_width`,
  `alternate_lines`, `alternate_width` and `alternate`, `dummy_cycles`,
  `data_lines`, `ddr`, `ddr_hold`, `instruction_once`. The functional
  mode is the verb's, so one read command serves an indirect read and
  the window alike. `qspi_command_ok` is the chapter's rules (at most 31
  dummy cycles, at least one phase), `qspi_read_needs_turnaround` the
  dummy cycle a two- or four-line read must have.
- `QspiConfig`: `prescaler`, `sample_shift`, `fifo_threshold` (1 byte to
  the whole FIFO), `address_bits` (FSIZE + 1, 1..32), `cs_high_cycles` (CSHT + 1,
  1..8), `clock_mode3`; `qspi_config_ok` the fields' bounds. The
  arithmetic beside it: `qspi_clock_hz(hclk, prescaler)`,
  `qspi_prescaler_for(hclk, max_hz)` (the fastest legal divisor),
  `qspi_cs_high_cycles_for(clk, ns)` (0 when eight cycles are not enough),
  `qspi_address_bits(bytes)` (0 for a size that is not a power of two).
- `Quadspi`, the block, a type with static members only: `clock`, `reset_block`; `init<cfg>()` (static_assert) and `init(cfg)`
  (false and nothing written outside the fields) - the gate, an abort of
  anything in flight, CR and DCR, the enable; `release`; the readbacks
  `prescaler`, `fifo_threshold`, `address_bits`, `cs_high_cycles`; the
  status `busy`, `fifo_level`, the five flags and `clear_flags`;
  `abort(spins)`. Then the modes: `command(c, address)` for a command
  with no data phase, `write(c, address, data, len)` and
  `read(c, address, data, len)` in indirect mode, each answering a
  `QspiStatus` (`ok`, `refused` with nothing written, `error` for TEF,
  `timeout` for a wait that ran out - and a failed command aborted so the
  block is at rest); `poll(c, address, bytes, mask, match, interval,
  match_any, status)` for automatic status polling, stopping on the match
  (APMS) and handing back the last bytes read, on a time-out too; `map(c)`, `mapped()`,
  `unmap()` and `window()` for memory-mapped mode, `map` refused where the
  manual gives no window; `interrupts(QspiEvents)` and the ISR body
  `isr()`, which reports the five events and clears the four that are
  flags. `ccr_word(c, fmode)` is the command word, canonical - a skipped
  phase leaves its width field zero too.

## How to use it

The device's words stay with the device: every opcode, dummy count and
register below is the MT25QL128ABA's table 18, spelled as a
`QspiCommand` beside the program that talks to it - the driver knows
phases and lines and nothing of any device.

```cpp
#include "stm32f4/quadspi.hpp"   // or stm32g4/
using namespace brio;

constexpr QspiConfig cfg{
    .prescaler = qspi_prescaler_for(SysClock::hz, 133'000'000u),   // 90 MHz at 180
    .fifo_threshold = 4,
    .address_bits = qspi_address_bits(16u * 1024u * 1024u),        // 24
    .cs_high_cycles = qspi_cs_high_cycles_for(90'000'000u, 50u)};  // 5

constexpr QspiCommand write_enable{.instruction = 0x06};
constexpr QspiCommand read_status{.instruction = 0x05, .data_lines = QspiLines::one};
constexpr QspiCommand page_program{.instruction = 0x02, .address_lines = QspiLines::one,
                                   .data_lines = QspiLines::one};
constexpr QspiCommand quad_io_read{.instruction = 0xEB, .address_lines = QspiLines::four,
                                   .dummy_cycles = 10, .data_lines = QspiLines::four};

// the six pads in their alternate functions first (the board's), then:
Quadspi::init<cfg>();
(void)Quadspi::command(write_enable);
(void)Quadspi::write(page_program, 0x1000, data, 256);
uint32_t last = 0;   // WIP down: RDSR every 16 clocks, bit 0 against 0, stop on the match
(void)Quadspi::poll(read_status, 0, 1, 0x01u, 0x00u, 16, false, last);

if (Quadspi::map(quad_io_read)) {           // then the flash is memory
    const volatile uint8_t* flash = Quadspi::window();
    const uint8_t b = flash[0x1000];
    (void)Quadspi::unmap();                 // before the next indirect command
}
```

An interrupt-driven program binds `QUADSPI_IRQHandler` to a body that
calls `Quadspi::isr()` and arms `interrupts({.transfer_complete = true})`
around the transfer; it does not then wait on the blocking verbs' flags,
which complete on BUSY.

## What it costs

`read()` and `write()` wait for the wire: the core is busy for the whole
transfer, and interrupts are never masked. `read()` looks at the FIFO's
level once per burst and takes words while four bytes are there; `write()`
looks at the level and stores a byte, for each byte. Measured on the
STM32F469 at 180 MHz with CLK at 90 MHz, 4 KB: one line 367 us and two 186,
the wire's pace (364 and 182); four lines 113 us, 36 MB/s against the
wire's 45, which is the loop's pace and not the wire's. Through the window
in words, 92 us: the wire. The figures are of the loops this driver has;
letter p of the suite prints them for the chip it runs on.

## The suite

`test/st/quadspi_v1_suite.hpp` runs on the block's model on a PC
(`ctest -R test_st_quadspi_v1`; `brio/host/sim_quadspi_v1.hpp`, with a
flash made of RAM behind it, `brio/host/sim_serial_nor.hpp`) and on a board
(`test_st_quadspi_v1` of the family). It needs the six pads and nothing that
holds one of them: the line received on is held by a pull, so what is counted is bytes,
flags and cycles of CLK, and the bits sent are read back from the pads by
the program itself at the slowest CLK. With a flash on the pads it keeps it
deselected for all that, and talks to it in the last four letters.

| Letter | What it judges |
|---|---|
| a | the gate closed and every register zero at reset; CR and DCR as the configuration says at both ends of every field; `release()` |
| b | each refusal, and that none writes a register |
| c | what each verb writes: the command word against 13.5.6, the length, the address, the alternate bytes, the polling's registers; AR cleared by `map()` |
| d | `read()` of every length from 1 to twice the FIFO and five: the bytes, none past the end, the block at rest |
| e | the FIFO in a read: full and parked, FTF against FLEVEL for every threshold, DR by word, half-word and byte |
| f | the FIFO in a write: the start on the first byte, the count, FTF, a write starved |
| g | every bit on the wires: instruction, address, alternate byte, dummy cycles, data, on one, two and four lines, one edge and both, IO2 low and IO3 high where the manual says; the instruction sent once (SIOO) |
| h | NCS: high between commands for the time asked for, low one cycle before the first edge; CLK's rest level in modes 0 and 3 |
| i | the cycles of CLK each phase takes, and the divisor |
| j | the abort of a read parked, of a command half way, of a write starved, of a block at rest; time-outs; a verb begun with another command still going out; `init()` and `release()` under a command |
| k | the transfer error at the flash's size, for each verb; one left standing, where BUSY falls behind it, not taken by the next verb for its own |
| l | status polling: AND, OR, the mask, one to four bytes, a status that changes, a match left standing |
| m | status polling: the interval, and going on without APMS |
| n | the interrupts, one enable at a time |
| o | the window: loads of each width, the block reading ahead, closed, opened again and over an open one with AR at 0 each time; `map()` whose bound runs out |
| p | nothing: it prints what the verbs cost the core |
| r | a flash: its identity, its discovery table, the write enable latch |
| s | a flash: a subsector erased, sixteen pages written, read back |
| t | a flash: every read command gives the same bytes, the sample shifted too; reads on both edges are printed |
| u | a flash: through the window by bytes, half-words, words, and from anywhere |

Three things the manual does not say are printed and not judged: the order
of an alternate field of more than one byte, whether a command with no
address looks at what AR holds, and whether the first byte of a write
waits in the FIFO or outside it. The manual's figure for when a parked read
goes on (13.3.5: four bytes free, "FLEVEL <= 11") contradicts itself for a
FIFO of 32 bytes, and no letter judges it.

On the model the suite runs with both FIFOs and at four core speeds; what
no board can stage is in `test/test_st_quadspi_v1/main.cpp`: the extra byte
of 2.4.1, data that comes later than half a cycle, a transfer error with
BUSY down.

## Bench findings

Taken on the 32F469IDISCOVERY (STM32F469NI at 180 MHz, CLK at 90 MHz) with
its MT25QL128ABA, by the STM32F4 driver this one was made from: the same
register sequences but for the end of a read (2.4.1 above). **The version's
driver and its suite have not run on silicon.**

- **The block at reset**: the AHB3 gate closed, every one of the eleven
  registers zero (table 94); after `init` CR and DCR read back PRESCALER
  1, FTHRES 3, FSIZE 23, CSHT 4, and the vector is 91.
- **The device answers as its datasheet says**: READ ID 20 BA 18 10 40
  00 and fourteen bytes of unique id (table 16; the extended id's bits
  1:0 = 00, a uniform 64 KB sector device); the SFDP table opens with
  'SFDP', revision 1.6, two parameter headers; the status register 00h,
  the flag status register 80h (ready, no error), the nonvolatile
  configuration register FFFFh (the delivery state, never written), the
  volatile one FBh (dummy cycles at default, XIP off, continuous wrap),
  the enhanced volatile one FFh - the chip as Micron ships it, plus the
  4 KB the suite programs.
- **The last subsector, erased and programmed**: WRITE ENABLE sets the
  latch; the 4 KB SUBSECTOR ERASE at 0xFFF000 completes in 3.7 ms on a
  blank subsector and 15.6..16.7 ms on one holding data (tSSE 50 ms
  typical, 400 maximum), the block's AUTOMATIC STATUS-POLLING mode
  seeing WIP fall and stopping on the match; sixteen PAGE PROGRAMs of 256
  bytes at 183 us a page (188 at most; tPP 120 us typical, 1800 maximum),
  each behind its own WRITE ENABLE; the latch clear afterwards; the 4 KB
  read back byte-exact.
- **Five read commands, one array**: READ 03h at 45 MHz, FAST READ 0Bh,
  DUAL OUTPUT 3Bh, QUAD OUTPUT 6Bh and QUAD I/O EBh at 90 MHz all give
  the same 4 KB, in 731 / 367 / 186 / 114 / 113 us - the one- and two-line
  reads at the wire's pace (4 KB at 90 MHz on one line is 364 us), the
  four-line ones at the pump's (36 MB/s against the wire's 45, the level
  read once a burst and the FIFO taken in words).
- **The dummy cycles against table 9**: quad I/O at 90 MHz is byte-exact
  with the default ten dummy cycles and with the seven the table allows
  (97 MHz); with six (86 MHz in the table) it still read right on this
  part at room temperature - margin the table does not promise, printed
  and not judged. The volatile configuration register takes each count
  and gives it back.
- **The FIFO and the flags**: a read left alone parks at FLEVEL 32 with
  FTF set, BUSY up and TCF down, and the clock stalls until the program
  reads; a word read of DR is four bytes, the first at the bottom; TCF
  rises with the 64th byte out and CTCF clears it; an abort eight bytes
  into a 4 KB read brings BUSY and ABORT down and empties the FIFO, and
  the next read is whole; a read at the flash's size, or crossing it,
  raises TEF and ends as an error, while the last sixteen bytes read
  fine.
- **The interrupt**: TCIE armed over a 16-byte read enters the vector
  ONCE, the body reporting the transfer complete - after the finding
  above about the flag a poller must not share with the handler.
- **Memory-mapped mode**: with quad I/O and ten dummies as the read,
  every byte of the subsector reads through 0x9000 0000 + 0xFFF000 as
  the pattern, halfword and word loads agree, a 4 KB copy in words takes
  92 us (44.5 MB/s - the wire); BUSY stands after an access (the
  prefetch), AR reads 0 once mapped and then the address the bus last
  fetched (the register follows the bus in this mode, it is not the
  program's), `unmap()` brings BUSY down and an indirect read works
  again.
- **Deep power-down**: after B9h the device answers FF FF FF to READ ID;
  after ABh and 30 us the identity is back.

## Not covered yet

Driver gaps:
- **Dual-flash mode (DFM, FSEL)**: two flashes read as one, or the second
  one chosen. The second bank's pads and the even-length rule are not in
  the driver.
- **The DMA**: DMAEN is never set; the indirect verbs pump the FIFO with the
  core. Each family's page names the request.
- **The timeout counter (TCEN, LPTR)**: declined, 2.4.4 above.
- **A `poll()` on two or four lines with no dummy cycle** is not refused, as
  `read()` refuses it; nor is DDR with the sample shifted or the prescaler
  at 0, which the manual forbids (13.3.9, 13.3.10). The model reports them.
- **An unbounded read** (DLR all ones) and an execute-in-place mode of a
  flash (`instruction_once` is the block's half of it; the flash's half, its
  entry and its way out, is the program's).
- **A write's loop asks the FIFO's level for each byte**: its cost on four
  lines was not measured.

Implemented, not bench-verified:
- everything in its present form (above); DDR reads, `sample_shift` and
  `clock_mode3`, and the interrupts beyond TCIE, which no silicon has seen
  from any driver of brio's;
- the bus error of a load past the flash's size or from a closed window:
  the manual's promise, not staged - it needs a fault handler that
  returns.
