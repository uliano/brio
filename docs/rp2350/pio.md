# PIO (RP2350)

This document is for a programmer who needs an interface the chip has
no dedicated block for, or one more of a kind it has: a serial port on
any pad, a square wave or a PWM, a sampler, or a protocol of the
program's own, run by the programmable I/O on either of the chip's two
processor architectures. The PIO is three blocks of four small state
machines each, running short programs from a shared instruction memory
and moving data through FIFOs a processor or a DMA channel serves.
`brio/rp2350/pio.hpp` gives three layers over it: an assembler (the
instructions as constant encoders, a program as `PioProgram<N>`), the
resources (`Pio<n>` the block, `PioSm<n, sm>` one machine), and four
tasks, the chapter's own programs ready to use: `PioUartTx` and
`PioUartRx`, a serial port on any pad; `PioSquareWave`; and `PioPwm`, a
PWM a program drives through `util/pwm_channel.hpp`'s `PwmChannel`. (A
task, in brio, is the driver layer over a resource, named for what it
does, that owns the whole configuration of the peripheral for that use
([design/overview.md](../design/overview.md)); these four are polled and
use no interrupt.)

The smallest use, a serial port on two pads, is an excerpt of the block
under "How to use it" below:

```cpp
using Tx = brio::PioUartTx<0, 0, 13>;         // PIO0, machine 0, GPIO 13
using Rx = brio::PioUartRx<0, 1, 15>;
Tx::init(clock, 115'200);
Rx::init(clock, 115'200);
Tx::write_wait('A');
if (const auto b = Rx::read_wait()) { got(*b); }
```

Line by line: `Tx` names a transmitter on PIO0's machine 0 driving GP13,
`Rx` a receiver on the same block's machine 1 reading GP15 (pin numbers
are the system's GPIO numbers; the task converts them through the
block's window, below); `init(clock, baud)` takes the clock task's tag
object `clock` for clk_sys's rate, solves the machine's divider for
eight cycles a bit, places the program in the block's instruction
memory, hands the pad to the block and starts the machine, the receiver
with a pull-up on its pad by default; `write_wait()` waits, bounded,
for room in the transmit FIFO and pushes the byte; `read_wait()` waits,
bounded, for a byte and answers nothing when none came; `got()` stands
for the program's own use of it. The two pads are joined by a wire here,
the suite's GP13 -> GP15.

What decides correctness even there. The block must be out of reset:
every PIO block is held in reset at power-up (`rp2350/resets.hpp`), no
task's `init()` releases it, and `Pio<n>::reset()` does, cycling it to
its reset state - the suite calls it for all three blocks at the start
of each letter; what a task does on a block still held in reset is not
measured. The clock task must have run first, since the divider is
computed from the rate the clock type claims and not read from the
hardware. Each `init()` answers false when the divider cannot reach the
rate, when the pad is outside the block's window of 32 GPIOs (GP0..31
or GP16..47, set by `Pio<n>::gpio_base()` for every machine of the
block) or when the block's 32-instruction memory has no free run long
enough for the program; the excerpt discards that answer. The waits
spin, bounded, and mask nothing: the tasks belong to setup in `main()`
or to an active object's handler (an active object is a component of a
brio program with its own event queue, served one event at a time by
the kernel, [docs/learn/introduction.md](../learn/introduction.md)).

The rest of this page, in order: the documents of record; what the
silicon does (the machines and their instruction set, then what this
chip added to the RP2040's PIO, item by item); the types and verbs; how
to use it, with the window moved, a program of one's own and two blocks
started on one cycle; the bench findings; and what is not covered.

## Documents of record

The RP2350 datasheet (build 80d627281ed5), chapter 11
whole - 11.1.1 (what this chip added to the RP2040's PIO), 11.2 (the
programmer's model: the programs, the control flow, the registers and
shift counters, the FIFOs, the stalls, the pin mapping, the flags), 11.4
(the instruction set and its encoding, including the forms that are
new), 11.5 (the functional details: the side-set, the wrap, the FIFO
join, autopush and autopull, the clock dividers, the GPIO mapping and its
priority, the forced instructions), 11.6 (the examples), 11.7 (the
registers) - and 9.4 for the pin functions. Appendix D carries no erratum
against this block; RP2350-E9, which is the pads', is why no letter of
the suite reads an undriven pin. The driver: `brio/rp2350/pio.hpp`
(`Pio<n>` the block, `PioSm<n, sm>` the machine, the four tasks) over
`pin.hpp`, `resets.hpp`, `core.hpp`, `dma_engine.hpp` and
`pio_program.hpp`, which holds the assembler, a machine's settings with
the register words they make, and the four tasks' programs. That last
file needs no device description, so a PC compiles it, and
`brio/host/sim_pio.hpp` runs the same program words on a model of the
three blocks; and
`util/pwm_channel.hpp` for the PwmChannel the PIO PWM satisfies. The
reference suite: `test_rp2350_pio` (a letter is one command key of the
suite's console and the group of verdicts it runs, `z` the key that runs
the five wireless letters together) - letters a, b, h, j and m wireless, c,
d, e, g, i, k and l on two wires between the chip's own pads, and f on
both; the pair desk does not carry those wires
([../boards/weact-rp2350b.md](../boards/weact-rp2350b.md)), so the wire
letters run by name only, outside z, when they are fitted. On the WeAct
RP2350A the PWM wire's pads, GP17 and GP9, are the pair's links
([../boards/weact-rp2350a.md](../boards/weact-rp2350a.md)), so letter
e is not registered there, and letter b judges the window at 16 on GP22
alone, the QFN-60 bonding nothing above GP29. Two of
those letters put a [dma.md](dma.md) engine on a machine's FIFO, which is
what the request numbers here are for.

## What the silicon does

Three blocks of four state machines each - twelve machines against the
RP2040's eight - running sixteen-bit programs from a shared memory of
thirty-two instructions. Nine instructions - JMP, WAIT, IN, OUT, PUSH,
PULL, MOV, IRQ, SET -, every one taking one cycle of the machine's clock
and carrying, in its bits 12:8, a delay of up to 31 cycles and a side-set
of up to five pins, the split between the two the machine's
configuration. A machine has two 32-bit scratch registers, an output and
an input shift register with a counter each (autopull refills the OSR and
autopush empties the ISR at a threshold), a four-entry FIFO each way, a
16.8 clock divider off clk_sys (1 to 65536), four pin ranges - OUT, SET,
IN, side-set - each a base and a count modulo 32, a pin to branch on, and
a sticky option that keeps the last output asserted. Eight flags are
shared by a block's machines, raised, cleared and waited on by IRQ and
WAIT. Each FIFO is a DMA request. On one cycle the highest-numbered
machine writing a pin wins, and a machine's side-set beats its own OUT or
SET. An instruction written to SMx_INSTR executes at once, the program
resuming after - and a disabled machine executes those and nothing else,
which is how a program is started (a JMP to its offset) and how pins are
claimed before it runs (a SET). A JMP holds an absolute address, so a
program loaded at an offset has its JMPs relocated. All of that is the
RP2040's chapter too.

What is this chip's own (11.1.1), and what a driver has to say about each:

- **A version field.** DBG_CFGINFO's top four bits read 1 here and 0 on
  the RP2040, where they were reserved. It is the only thing in the
  chapter that lets a program ask the silicon whether the rest of this
  list exists.
- **GPIOBASE, and it changes what every pin number means.** A block still
  sees 32 GPIOs at a time; GPIOBASE picks which 32, and only the values 0
  and 16 are writable, so the two windows are GPIO0..31 and GPIO16..47.
  The register's own description is that it relocates GPIO 0 "from PIO's
  point of view", so everything a machine names in pin terms - the four
  ranges of PINCTRL, EXECCTRL's JMP_PIN, the index of a WAIT GPIO
  (measured: 11.4.3's "absolute GPIO index" is absolute against the
  input mapping, not against the window) - is counted from there,
  so on the QFN-80 a pad above GP31 is reachable only with the window
  moved, and with it moved a pad below GP16 is not reachable at all.
  Sixteen pads, GP16..GP31, are in both windows.
- **CTRL reaches the neighbouring blocks.** Three new bits say "do this
  to the machines named by NEXT_PIO_MASK and PREV_PIO_MASK as well":
  enable, disable, restart the clock divider. The blocks are a ring -
  PIO2's next is PIO0, PIO0's previous is PIO2 - and the point of the
  feature is simultaneity: one bus write starts machines of two blocks on
  the same cycle, which nothing else on this chip arranges.
- **All eight flags reach the interrupt lines.** IRQ0_INTE and IRQ1_INTE
  are sixteen bits here: four receive-FIFO sources, four transmit-FIFO
  sources, and the eight flags. On the RP2040 the upper four flags were
  visible to the machines and to no interrupt.
- **SHIFTCTRL.IN_COUNT** masks the IN-mapped pins above a count to zero.
  It matters most to `MOV X, PINS`, which otherwise has no way at all to
  say how many pins it meant and returns the whole rotated bank.
- **The receive FIFO as four registers.** FJOIN_RX_PUT disables the
  receive queue and hands its four cells to the machine as randomly
  addressed storage (the PUT instruction), with the system reading them
  at RXFn_PUTGETm: a status register a program keeps up to date and
  nobody blocks on. FJOIN_RX_GET is the mirror - the system writes, the
  machine reads (GET) - and is how a program is given a parameter while
  it runs. Both together give the machine four more scratch registers and
  shut the system out. Setting either clears FJOIN_TX and FJOIN_RX, and
  changing any join discards what the FIFOs held.
- **Four new instruction forms** (11.4), all of them sharing opcodes with
  instructions the RP2040 had: WAIT on JMP_PIN plus an offset of 0..3
  (source 3, which was reserved), so a WAIT can use the machine's own
  branch pin instead of the IN mapping; MOV to PINDIRS (destination 3,
  reserved), which turns every OUT-mapped pin around in one instruction
  and past a SET's five-pin limit; the IRQ flags as a source for
  `MOV X, STATUS`, so a program can branch on a flag where before it
  could only block on one; and an IRQ index whose two most significant
  bits choose a scope - this block, the previous block, this block
  relative to the machine's number, the next block - with no cycle of
  delay between blocks. That last one is where the RP2040's single
  `relative` modifier went: relative is one of the four scopes, and it
  keeps its old bit pattern.

Each FIFO is still a DMA request, and PIO0's and PIO1's sixteen keep the
numbers they had on the RP2040; PIO2's eight are new behind them, which is
what pushed every other peripheral's request up the table
(`rp2350/dma_engine.hpp`). PIO0, PIO1 and PIO2 are functions 6, 7 and 8,
and every pad of this chip offers all three (9.4).

## Types and verbs

- The assembler: `PioInstr`, `pio_jmp(cond, address)`, `pio_wait(
  polarity, on, index)`, `pio_wait_irq(polarity, flag, scope)`,
  `pio_wait_jmppin(polarity, offset)`, `pio_in(from, bits)`, `pio_out(to,
  bits)`, `pio_push(if_full, block)`, `pio_pull(if_empty, block)`,
  `pio_put(entry)` / `pio_put_y()`, `pio_get(entry)` / `pio_get_y()`,
  `pio_mov(to, from, op)`, `pio_irq(flag, clear, wait, scope)`,
  `pio_set(to, data)`, `pio_nop()`, with `PioJmp`, `PioWaitOn` (whose
  fourth source is `jmppin`), `PioIn`, `PioOut`, `PioMovTo` (whose third
  destination is `pindirs`) / `PioMovOp` / `PioMovFrom`, `PioSetTo` and
  `PioIrqScope` (here, prev, relative, next); `PioSideSet` (count,
  optional, pindirs) and `pio_side_delay(instr, side, value, delay)` /
  `pio_delay`; `pio_relocate(instr, offset)`; `PioProgram<N>` (the code,
  the wrap points, the side-set shape; `valid()`); `PioClockDiv` (16.8, 0
  for 65536) with `pio_clock_div_for(sys_hz, hz)` and `pio_sm_hz`. Every
  encoding in this list is pinned at compile time against the words the
  vendor's own assembler produces.
- `PioSmConfig` (the divider, the wrap points, the side-set, the JMP pin,
  sticky and inline-enable outputs, the STATUS source, the FIFO join,
  both thresholds and directions, autopull and autopush, the input count,
  the four pin ranges) with `pio_sm_config_valid` and the three register
  words - and every pin field in it is the block's index, not a system
  GPIO number; `PioFifoJoin` (none, tx, rx, rx_put, rx_get, rx_putget);
  `PioStatus` (tx_level, rx_level, irq_flag) with `PioStatusIrq` and
  `pio_status_irq(flag, where)` for the STATUS_N value an IRQ source
  wants; `PioInterrupt::rx_not_empty(sm)` / `tx_not_full(sm)` / `flag(f)`
  for f in 0..7 / `all_flags` / `all`; `PioNeighbours` (the two four-bit
  masks a CTRL write carries).
- `Pio<n>` for n in 0..2: `index`, `next_index` / `prev_index` (the
  ring), `reset` / `hold`, `pin_function`, `irq(line)`, `dreq_tx(sm)` /
  `dreq_rx(sm)`; the window: `gpio_base()` read and written,
  `pin_index(gpio)`, `sees(gpio)`, `gpio_window`; the memory:
  `load(program, offset)`, `place`, `add` (first fit), `unload`,
  `used_slots`; the machines: `enable(mask)` / `disable` / `enabled`,
  `restart(mask)`, `restart_clocks(mask)`, and the three that reach the
  neighbours - `enable_across`, `disable_across`,
  `restart_clocks_across`; the status words: `fifo_status`, `fifo_debug`
  / `clear_fifo_debug`, `fifo_levels`, `version` / `memory_size` /
  `machine_count` / `fifo_depth` (DBG_CFGINFO), `pad_out` / `pad_oe`
  (what the block is driving, level and direction), `sync_bypass`; the
  flags: `flags`, `flag(f)`, `clear_flags`, `raise_flags` (IRQ_FORCE,
  visible to the machines); the lines: `interrupts(line, mask, on)`,
  `interrupts_only`, `raw_pending`, `pending(line)`, `force`, `isr(line)`
  (the raised-and-enabled sources, a flag source cleared).
- `PioSm<n, sm>`: `configure(config)` (the machine disabled first),
  `init(program, offset, config)` (the wrap points from the program,
  restarted, the FIFOs drained, the PC at the offset - still disabled),
  `enable(on)`, `restart`, `clock(div)`, `exec(instr)` / `exec_wait` /
  `exec_stalled`, `address()`, `instruction()`, `pin_directions(base,
  count, output)` / `pin_levels(base, count, high)` (a SET on the side
  with PINCTRL borrowed; `base` is the block's index), the FIFOs:
  `tx_full` / `tx_empty` / `rx_full` / `rx_empty`, the levels, `push` /
  `pop` and their bounded waits, `drain_rx` / `drain_tx`, the four FDEBUG
  flags and their clear, `tx_address` / `rx_address` /
  `rx_top_byte_address` (the top byte of an entry for a byte engine),
  `putget(entry)` (the system's end of the PUT and GET modes), `dreq_tx`
  / `dreq_rx`, the two interrupt source masks.
- The tasks, which take system GPIO numbers and convert them through the
  block's window, refusing a pad the window does not cover:
  `PioUartTx<n, sm, pin>` (init(clock, baud): 11.6.3's program, eight
  cycles a bit, the FIFO joined; `write`, `writable`, `write_wait`,
  `idle`, `tx_address`), `PioUartRx<n, sm, pin>` (init(clock, baud,
  pull): 11.6.4's program with the frame check; `read` (the top byte),
  `readable`, `read_wait`, `frame_error()` - flag 4 + sm -, `overrun()` -
  the machine waited on a full receive FIFO since the last call, FDEBUG's
  RXSTALL read and cleared -, `rx_top_byte_address`),
  `PioSquareWave<n, sm, pin>` (init(clock, hz): a
  four-cycle wave), `PioPwm<n, sm, pin, period>` (a PwmChannel:
  `init(divider)`, `duty`; a pulse of (period + 1) x 3 machine cycles).
  Every other program is the application's, written with the encoders.

## How to use it

```cpp
using Tx = brio::PioUartTx<0, 0, 13>;         // PIO0, machine 0, GPIO 13
using Rx = brio::PioUartRx<0, 1, 15>;
Tx::init(clock, 115'200);
Rx::init(clock, 115'200);
Tx::write_wait('A');
if (const auto b = Rx::read_wait()) { got(*b); }

using Blink = brio::PioSquareWave<2, 0, 17>;   // the third block
Blink::init(clock, 1'000'000);                 // a 1 MHz wave, the divider solved
```

A pad above GP31, which wants the window moved first - and moving it
moves every machine of the block:

```cpp
brio::Pio<1>::gpio_base(16);                   // now GPIO16..47
using Far = brio::PioSquareWave<1, 0, 40>;
Far::init(clock, 100'000);                     // refuses if the window does not cover GP40
```

A program of one's own, with the receive FIFO as a status register the
program updates and nothing blocks on:

```cpp
constexpr brio::PioProgram<5> counter = [] {
    brio::PioProgram<5> p{};
    p.code = {
        brio::pio_wait(true, brio::PioWaitOn::pin, 0),    // a rising edge
        brio::pio_wait(false, brio::PioWaitOn::pin, 0),   // and its falling one
        brio::pio_mov(brio::PioMovTo::isr, brio::PioMovFrom::y),
        brio::pio_put(0),                       // into cell 0: this never stalls
        brio::pio_jmp(brio::PioJmp::y_dec, 0),  // Y counts the periods, downwards
    };
    return p;
}();
using Sm = brio::PioSm<0, 2>;
const auto at = brio::Pio<0>::add(counter);
brio::PioSmConfig c{};
c.clock = *brio::pio_clock_div_for(clock_hz(clock), 1'000'000);
c.in_base = *brio::Pio<0>::pin_index(15);
c.fifo_join = brio::PioFifoJoin::rx_put;
Sm::init(counter, *at, c);
Sm::enable(true);
const uint32_t periods = 0u - Sm::putget(0);    // read whenever, from anywhere
```

Two blocks started on the same cycle:

```cpp
// PIO0's machine 0 and PIO1's machine 3, in one write to PIO0's CTRL
brio::Pio<0>::restart_clocks_across(0x1, {.next = 0x8});
brio::Pio<0>::enable_across(0x1, {.next = 0x8});
```

## Bench findings

All of them but the last on an RP2350 in the QFN-80 package, **stepping A2**, clk_sys
at 150 MHz, and all of them on BOTH architectures: `test_rp2350_pio`
reported **30 pass, 0 fail** on the Cortex-M33 pair and on the Hazard3
pair, from one source, each on three flash-and-run cycles, with the two
wires fitted; its z, the five wireless letters before letter o, reports 25 on each half. No verdict of
this chapter reads differently between the halves.

- **VERSION 1 ON ALL THREE BLOCKS**, with thirty-two instructions, four
  machines and FIFOs four deep, which is the whole of DBG_CFGINFO; PIO0
  out of reset reads CTRL 0, FSTAT 0x0F000F00 (both FIFOs empty on every
  machine) and GPIOBASE 0. The instruction encodings are held against the
  vendor assembler's own words at compile time, the four forms this chip
  added among them, and a program loaded at an offset runs with its JMPs
  relocated: the probe pushes 5, ~3, 3 reversed and the value its
  countdown ended at, and parks.
- **GPIOBASE TAKES 0 AND 16 AND NOTHING ELSE.** With the window at 0 a
  free pad at GP22 is index 22 and GP40 is outside; with it at 16 that
  same pad is index 6, GP13 falls outside and GP47 is index 31. The same
  machine driving that one pad from each window shows it in DBG_PADOE at
  **bit 6 with the window at 16 and bit 22 with it at 0** - the register
  being the BLOCK's view and not the system's.
- **THE FOUR TASKS ON THE WIRE.** The square wave asks for 1 MHz, 100 kHz
  and 10 kHz and a second machine counts **1000050 / 999950 Hz, 100000 Hz
  and 10000 Hz** at the far end. The serial port carries 64 bytes exact
  at 115200, 1 Mbaud and 3 Mbaud in **5566, 641 and 213 us** against the
  wire's own 5555, 640 and 213; a 200 us break raises the receiver's frame
  flag, delivers nothing, and the receiver takes the next byte once the
  line is idle. The PIO PWM at 250, 500 and 750 of 999 is counted at
  **250-251, 500-501 and 749-750 per mille** by a machine at the other end
  of GP17 -> GP9.
- **ALL EIGHT FLAGS REACH A LINE, which four could not on the RP2040.**
  Flag 7 forced alone raises INTS 0x8000 and gives **exactly one**
  interrupt entry - so the clear inside the ISR body is seen before the
  handler returns, and no posted write lands late here; all eight
  together read INTS 0xFF00 and the ISR leaves the flags at zero. An IRQ
  WAIT holds its machine at the instruction after the IRQ until the
  system clears the flag, and the receive FIFO's not-empty source
  delivers 32 bytes in 32 entries.
- **THE RING AND THE NEIGHBOUR MASKS.** PIO0's `irq next 3` lands on PIO1,
  PIO2's on PIO0 - the wrap from the last block to the first - and PIO1's
  `irq prev 5` on PIO0. One write to PIO0's CTRL with a neighbour mask
  starts PIO0's machine 0 and PIO1's machine 3 together (SM_ENABLE 0x1 and
  0x8), and one more stops both.
- **A SAMPLER'S RATE IS ITS OWN, ITS DUTY IS THE WIRE'S.** One instruction
  with autopush fills the joined receive FIFO with eight words - 256
  samples at clk_sys - of a 37.5 MHz square wave: **127 to 128 transitions
  and 37.35 to 37.65 MHz read back**, within one per cent. The ONES are
  192 of 256 and not 128, the words reading 0x77777777 or 0xBBBBBBBB: with
  only four samples to a period, the pad that drives, the jumper and the
  pad that reads do not carry a rise and a fall in the same time, and 6.7
  ns of difference IS a whole sample. The same sampler on a 2.34 MHz
  wave - 64 samples to a period - reads **132 ones of 256**, half of them
  within two per cent, which is what places the distortion on the wire and
  not on the program.
- **THE RECEIVE FIFO AS FOUR REGISTERS.** Under FJOIN_RX_PUT a machine
  writes cell 2 and cell 0 and the system reads back 21 and 6 at
  RXFn_PUTGETm with nothing blocking; under FJOIN_RX_GET the system writes
  0x12345678 and 0x0BADC0DE into cells 1 and 3 and the machine reads them
  out through GET.
- **THE MASKED INPUT AND THE NEW PIN FORMS.** With IN_BASE at GP13,
  SHIFTCTRL's IN_COUNT set to 1 makes `MOV X, PINS` read 0x1 with the pad
  high and 0x0 with it low, and IN_COUNT 3 reads 0x5 - the three pads from
  the base, and the two above GP13 are pads ANOTHER function is driving,
  so a block does read a pad it does not own. `mov pindirs, ~null` turns
  every OUT-mapped pin into an output in one instruction (DBG_PADOE 0 ->
  0x2000) and `mov pindirs, null` back. A WAIT on the machine's own branch
  pin holds while GP15 is low and goes on the moment the wire pulls it
  high.
- **A FIFO IS A DMA REQUEST, which is what makes a PIO program a
  peripheral.** 256 bytes at 1 Mbaud from one machine's transmit FIFO to
  another's receive FIFO, a byte engine at each end and the processor
  touching neither, arrive byte-exact in **2572 to 2573 us** against the
  wire's 2560. And the sampler with a WORD engine on its joined receive
  FIFO collects **8192 samples in 8197 us** at one a microsecond - the
  capture as long as the buffer instead of as long as four entries -
  reading **4096 ones of 8192, 500 per mille exactly**, of a 31.25 kHz
  square wave.
- **THE CORNERS, WITH NO WIRE** (letter m, ten runs of ten on each half).
  `irq 0 rel` raises flag 1, 2, 3 on machines 1, 2, 3 and nothing else,
  and `irq 1 rel` on machine 3 raises flag 0 (the modulo-4 sum);
  `wait 1 irq 0 rel` on machine 2 stays stalled under flags 0, 1 and 3
  and leaves on flag 2, clearing it. MOV X, STATUS as a BRANCH: a machine
  pulling while its TX level is at or past two takes 1, 2 and 3 of four
  words and leaves one; with STATUS_SEL on a FLAG, STATUS reads zero with
  flag 5 down and all ones with it up, in this block and - through
  `pio_status_irq(5, next)` - in the next one. LOCKSTEP: two square waves
  of one program at divider 1000 on GP6 and GP7, sampled in one SIO word,
  disagree on **52 to 97 % of 100 000 samples** when started 10 us apart
  (0.5 to 2.5 machine cycles of offset) and on **none** once
  `restart_clocks` and one enable start them - and on none ACROSS TWO
  BLOCKS, PIO0's CTRL alone restarting and starting a machine of PIO0
  and one of PIO1 through NEXT_PIO_MASK, GP7 high on half the samples.
  THE 65536 DIVIDER: CLKDIV 0 on PIO1's machine 2 gives the four-cycle
  wave **572 periods in a second** (572.2 Hz). PIO2's MACHINES 2 AND 3
  carry the serial tasks on ONE pad, the receiver reading the
  transmitter's output through the pad's input: 64 bytes exact at
  115200 and at 1 Mbaud. FJOIN_RX_PUT + GET makes the four cells the
  machine's: 21 and 9 PUT and GOT back, the system's write into a cell
  lost; the system's READ is not refused and what it returns is not
  defined - the cell's value on nine runs of ten, other bits (0xE9B97BF1,
  0x69B97F71) on the first run after a flash. And WAIT 1 GPIO 6 is
  released by GP6 with GPIOBASE 0 and by **GP22** with GPIOBASE 16: the
  index moves with the window.
- **THE RECEIVER'S FULL FIFO** (letter o, wireless, PIO2's machines 2 and
  3 on one pad), on the RP2350A, stepping A4, both halves: the program's
  blocking push stalls the machine on a full FIFO, and the frames that
  cross the pad meanwhile are never sampled. Forty numbered frames read
  from 20 frames after the first start bit - the push completing in the
  twentieth frame's stop bit, the line high: 29 delivered, 11 lost,
  RXSTALL set and the frame flag down, on five runs, every byte read a
  frame sent, in order. A loss was then reported by nothing; `overrun()`
  is that RXSTALL. A push completing inside a frame can make a byte up
  (`overrun()`'s comment): the letter now stages it, owed below.

## Not covered yet

Driver gaps, each with its reason:

- The chapter's other examples (the duplex SPI, WS2812, Manchester,
  differential Manchester, I2C, addition): programs an application writes
  with the encoders; the four here are the ones the suite can measure
  with the wires on this desk.
- OUT EXEC and MOV EXEC (an instruction from the data stream): the
  encoders make one, the relocation of a JMP inside it is the
  application's; a program that needs it is the first user.
- The synchronizer bypass and the sticky and inline-enable outputs:
  written by the configuration, no program here depends on them.
- The security half of 11.1.1 - a non-secure block seeing only non-secure
  GPIOs, and the cross-block link severed between blocks of different
  accessibility: everything this stratum runs is Secure, as the bootrom
  hands over, so ACCESSCTRL is read by no driver of this target.

Implemented but not bench-verified, each with what would measure it:

- Letter e in the QFN-60: its wire, GP17 to GP9, ends on two of the
  WeAct RP2350A's link pads, so the suite does not register it on that
  board; a QFN-60 board with those two pads free would run it. The rest
  of the suite runs there.
- `overrun()` judged by letter o (both full-FIFO episodes report it, the
  eight-frame control does not), the episode read only after the line
  went idle, and the push completing inside a zero data bit (the nine
  bytes before it whole, the receiver back in step by frame 21, what lies
  between printed): ten runs of the letter on each half.
