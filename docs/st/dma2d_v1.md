# DMA2D version 1, the Chrom-Art accelerator

This document is for a programmer who draws into a frame buffer and
wants the rectangles drawn by hardware: a fill in one colour, a copy, a
copy that converts between pixel formats, a blend of two images into a
third. `Dma2d` is the block, with the four operations as four functions
and the colour tables, events and bus throttle beside them;
`Dma2dSource`, `Dma2dOutput` and `Dma2dArea` describe an input, the
destination and the rectangle. It works beside a display controller and
without one.

The driver is `brio/st/dma2d_v1.hpp`, for the version 1 of ST's block
([README.md](README.md) says what a version is and how its description is
proven), which the STM32F4 carries. What a chip decides around it - which
parts have it, its clock gate, its interrupt line - is on the family's page,
[the STM32F4's](../stm32f4/dma2d.md). A program includes its family's
`dma2d.hpp` and writes `Dma2d`, this driver's `Dma2dV1` over the family's
table. Section numbers are RM0090's.

The smallest use, the first block of "How to use it" below: a 240x320
frame buffer of 16-bit pixels filled with red:

```cpp
brio::Dma2d::init();
const brio::Dma2dOutput frame{.address = fb.address(), .line_offset = 0,
                              .format = brio::Dma2dOutputColor::rgb565};
(void)brio::Dma2d::fill(frame, brio::argb8888(255, 0, 0, 255), {.pixels = 240, .lines = 320});
(void)brio::Dma2d::wait();
```

Line by line: `init()` opens the block's clock gate and clears every
flag, once before the first transfer; `frame` is the destination - the
address of the top left pixel (`fb` is an `LtdcFramebuffer`, whose
`address()` is its base; any 32-bit address will do), the number of pixels to skip at the end of
each line (none: the rectangle is the whole buffer) and the format the
pixels are stored in; `fill()` takes the colour in ARGB8888, packs it
into that format itself and starts the engine on a rectangle of 240
pixels by 320 lines; `wait()` spins until the engine is idle again.

What decides correctness even there. `fill()` returns as soon as the
engine has started, not when it is done: the destination belongs to the
engine until `wait()` answers true (or the transfer-complete event
arrives), and a CPU access before that races it. `fill()` answers false,
writing nothing, when the output or the rectangle is refused or a
transfer is still running; `wait()` answers false after 20 000 000 polls,
a stopped block. A buffer this engine writes must be `volatile` to the
CPU, because its address reaches the engine as an integer the compiler
cannot see dereferenced (the trap in the bench findings). And the
destination's memory must be working first: an external one is initialized
before anything points at it. And a colour table's load is not a transfer
`fill()` sees: wait for it with `wait_clut()` before starting anything
else, or the hardware drops the START and nothing says so. Nothing here
masks interrupts.

## Documents of record

| Document | What it gives here |
|---|---|
| RM0090 Rev 22, chapter 11 | the block; the section numbers of this page |
| ES0206 Rev 24 (STM32F42x, STM32F43x), ES0321 (STM32F469, STM32F479) | no item on the block |

Driver: `brio/st/dma2d_v1.hpp`, over the register description
`brio/st/regs/dma2d_v1.hpp`. Test suite: `test/st/dma2d_v1_suite.hpp` ("The
suite" below).

## What the silicon does

**It is a DMA that knows what a pixel is.** Rectangles rather than
runs: it fills an area with one colour, copies one area into another,
converts between eleven input formats and five output ones, and blends
two sources into a third - all with a line offset at each end, so a
rectangle inside a wider image is an address and two offsets and not a
loop. It is a bus master of its own: what it moves the CPU does not.

**The four modes are one engine with parts switched off** (11.3.11).
Register-to-memory writes one colour and fetches nothing.
Memory-to-memory fetches through the foreground FIFO as a plain buffer
with no conversion - the format field says only how wide a pixel is,
and the output's format is not consulted at all, which is why the
driver refuses a pair whose widths differ rather than writing a
rectangle of nonsense. Memory-to-memory with the pixel format converter
runs the foreground through its converter. The blending mode fetches
both sources, converts each and mixes them.

**The offsets are in pixels and the addresses are bytes.** FGOR, BGOR
and OOR count pixels of their own format (11.5.5), added at the end of
every line; FGMAR, BGMAR and OMAR are byte addresses that must be
aligned to the format's own width - four bytes for a 32-bit format, two
for a 16-bit one, one for the rest, which is 11.5.4's sentence with the
24-bit format (three bytes, no wider alignment than one) filled in.

**The silicon checks the configuration and answers with a flag, not a
refusal.** 11.3.11 lists a dozen ways to be wrong - a misaligned
address, a colour mode that is not one of the codes, an odd pixel count
or an odd line offset with a 4-bit format, a zero in either field of
NLR - and the engine answers all of them by raising CEIF when START is
written and transferring nothing. The driver checks what it can before
the store (`dma2d_source_valid`, `dma2d_output_valid`,
`dma2d_area_valid`) so that a caller gets a false instead of a flag;
what is left to the flag is what only the silicon knows.

**One transfer at a time, and a CLUT load is a transfer.** CR.START is
cleared by hardware at the end, on an abort, on an error and on a
configuration error; FGPFCCR.START and BGPFCCR.START are the same bit
for the two automatic colour-table loads, and 11.3.11 says a table load
cannot run beside a data transfer. A START made beside another operation is
dropped, and no flag tells (11.5.1, 11.5.8). An abort stops the transfer
and does not raise the transfer-complete flag; a suspend stops it where it
is and either resumes or is abandoned. Both work on a table's load too
(11.3.12). `start()` clears a SUSP left standing, in the store it makes
anyway; `load_clut()` writes nothing into the control register, and a program
that suspended an engine at rest calls `suspend(false)` before it.

**The engine writes the control register as well.** It clears START, SUSP
and ABORT when a transfer ends, at any instant. START and ABORT take a
written 1 and ignore a written 0, so the driver writes them as 0 whenever it
rewrites CR for another bit: a START written back as it was read, just as it
fell, would run the whole transfer again.

**The colour tables are two 256-word memories, filled two ways.** The
engine loads one out of memory by itself (the address in FGCMAR, the
size in FGPFCCR.CS as the count minus one, the format in CCM, then
START), or the CPU writes the words straight into FGCLUT/BGCLUT. The
CPU may not touch a table while the engine is using it: that raises
CAEIF.

**The blend is an equation with a stated rounding** (11.3.11): the
output alpha is the union of the two, each channel is the two weighted
by their alphas over that union, and "divisions are rounded to the
nearest lower integer". `dma2d_blend_alpha` and `dma2d_blend_channel`
are that equation in the integer arithmetic the silicon does, which is
what a test judges the block against.

**The alpha of each source can be kept, replaced or multiplied**
(11.5.8's AM field), and a source whose format carries no alpha gets
0xFF. The two alpha-only formats, A4 and A8, carry no colour at all:
the colour comes from FGCOLR or BGCOLR, which is what makes them a
stencil painted in one colour.

**The AHB dead time is the only bandwidth knob** (11.3.15): a
guaranteed minimum number of cycles between two of this master's
accesses, which is how a program stops it starving another master on
the same memory. A new value is taken at the next access, under a transfer
too.

## Types and verbs

**`Dma2dColor`** - the eleven input formats of table 53, whose first
eight are the display controller's own eight in the same order.
`Dma2dOutputColor` - the five output ones (there is no colour-table
generator, so an indexed output does not exist). With
`dma2d_bits_per_pixel` for both, `dma2d_format_indexed`,
`dma2d_format_alpha_only` and `dma2d_alignment`.

**`Dma2dSource`** - one input: the address, the line offset in pixels,
the format, the alpha mode and the ALPHA field, the colour an A4 or A8
source is painted in, and the colour table an indexed format needs
(address, entry count, format). **`Dma2dOutput`** - the address, the
line offset and one of the five formats. **`Dma2dArea`** - the
rectangle, `pixels` a line and `lines`.

**`Dma2dMode`, `Dma2dAlpha`, `Dma2dClutColor`, `Dma2dEvent`** - the
register's own codes, and `dma2d_event_mask` for the bit each event
holds in ISR, in IFCR and (eight higher) in CR's enables.

**The arithmetic, as free constexpr functions**: `dma2d_output_colour`
(what OCOLR must hold for a fill of a given format, from an ARGB8888
colour), `dma2d_source_alpha` (what a converter does to an alpha) and
`dma2d_blend_alpha` / `dma2d_blend_channel` (11.3.11's equation). And
the refusals: `dma2d_area_valid`, `dma2d_source_valid` and
`dma2d_output_valid`.

**`Dma2d`** - the block. `clock` and `reset`, `init` (the gate open and
every flag cleared); `busy` and `wait`, `abort` and `suspend`; the four
modes as four verbs - `fill`, `copy`, `convert` and `blend` - and
`start` for a shape they do not have; `load_clut`, `clut_busy`,
`wait_clut`, `clut_entry` (the CPU's own write) and `clut_word` (the
read back, deliberately not an overload of the setter); `interrupt`,
`flag`, `flags`, `clear` and `isr`; `watermark`; and `dead_time` both
ways. `irq_line` is the one vector.

## How to use it

A rectangle filled with one colour, the colour stated in ARGB8888 and
packed into the output's format by the driver:

```cpp
brio::Dma2d::init();
const brio::Dma2dOutput frame{.address = fb.address(), .line_offset = 0,
                              .format = brio::Dma2dOutputColor::rgb565};
(void)brio::Dma2d::fill(frame, brio::argb8888(255, 0, 0, 255), {.pixels = 240, .lines = 320});
(void)brio::Dma2d::wait();
```

A rectangle inside a wider surface - which is what the line offsets
are for, and the shape a "fill this box" verb really has:

```cpp
const brio::Dma2dOutput box{.address = fb.address() + 2u * (y * 240u + x),
                            .line_offset = static_cast<uint16_t>(240u - w),
                            .format = brio::Dma2dOutputColor::rgb565};
(void)brio::Dma2d::fill(box, colour, {.pixels = w, .lines = h});
```

A copy with a pixel format conversion - 16-bit pixels in, 32-bit out,
with the alpha the source has not:

```cpp
(void)brio::Dma2d::convert(
    {.address = source, .format = brio::Dma2dColor::rgb565},
    {.address = destination, .format = brio::Dma2dOutputColor::argb8888},
    {.pixels = 64, .lines = 32});
```

Two images blended into a third, the foreground on top:

```cpp
(void)brio::Dma2d::blend({.address = sprite, .format = brio::Dma2dColor::argb8888},
                         {.address = background, .format = brio::Dma2dColor::argb8888},
                         {.address = destination, .format = brio::Dma2dOutputColor::argb8888},
                         {.pixels = 64, .lines = 32});
```

An indexed source, its table loaded by the engine first - a table load
is a transfer and cannot run beside one:

```cpp
const brio::Dma2dSource indexed{.address = pixels, .format = brio::Dma2dColor::l8,
                                .clut_address = reinterpret_cast<uint32_t>(palette),
                                .clut_entries = 256};
if (brio::Dma2d::load_clut(indexed) && brio::Dma2d::wait_clut()) {
    (void)brio::Dma2d::convert(indexed, out, area);
}
```

Completion taken as an interrupt instead of waited for:

```cpp
brio::Dma2d::interrupt(brio::Dma2dEvent::transfer_complete, true);
brio::Dma2d::enable_interrupt();
extern "C" void DMA2D_IRQHandler() { const uint32_t seen = brio::Dma2d::isr(); ... }
```

Throttled, so that a display controller reading the same memory is not
starved:

```cpp
brio::Dma2d::dead_time(32, true);      // 32 AHB cycles between accesses
```

## What it costs

A transfer costs the CPU its set-up: `fill()` writes seven registers, a
source adds four, a colour table one more, and the engine moves every pixel after that. `isr()` is a
load, a test and a store: 6 instructions in all on a Cortex-M4, as the compiler
leaves them. `wait()` is a loop of one register read.

The suite's letter `p` prints the cycles of a start and of a pixel on the chip
that runs it.

## The suite

One suite judges the driver for every chip that carries the block:
`test/st/dma2d_v1_suite.hpp`. A letter is one group of verdicts, and on a board
one command key of the console. **No board has run it: it has run on the
block's model only.** Every pixel is judged in the memory the engine wrote, and
the bytes around the rectangle are judged untouched.

| Letter | What it judges |
|---|---|
| `a` | the clock gate, the reset line, every register's reset value |
| `b` | what each verb refuses, with no register written, no flag raised and no byte moved |
| `c` | fills: the five output formats, whole buffers and rectangles inside one |
| `d` | copies, offsets on both sides |
| `e` | the eleven input formats converted into ARGB8888 |
| `f` | the five output formats |
| `g` | the alpha kept, replaced and multiplied |
| `h` | two images blended, against 11.3.11's equation |
| `i` | the colour tables of both inputs, loaded by the engine and by the CPU |
| `j` | the configuration errors the driver's refusals do not reach |
| `k` | the events: each one's enable, flag and clear, and the interrupt's body |
| `l` | the watermark: raised with its line written and the transfer still under way |
| `m` | suspend and abort, of a transfer and of a table's load; what the two bits do to an engine at rest is printed |
| `n` | the dead time: read back, and a transfer stretched by it |
| `o` | the transfer error, of an address no memory answers |
| `p` | what a verb costs the CPU and a pixel the bus: printed, not judged |

```bash
(cd test && cmake --preset host && cmake --build --preset host --target test_st_dma2d_v1)
build-cmake/host/test_st_dma2d_v1
```

On a PC the letters run on the block's model (`brio/host/sim_dma2d_v1.hpp`),
which computes every pixel by the manual's rules, at several core and bus
speeds and with what the manual leaves open taken one way and the other. The
model reports each rule of the manual the driver breaks: one is a failure. The
suite's own strength was measured by breaking the driver on purpose: of 143
changes, each in a place a person gets wrong, the program tells 141. The other
two change nothing the block can see: a table's load configured and started by
one write of its register where the driver makes two, and an ABORT read as 1
and written back to an engine that has stopped since, which holds the bit at 0
(11.5.1).

On a board the suite is the application `test_st_dma2d_v1` of the family's
project. It wants no wire and no display:

```bash
brio flash f429 test_st_dma2d_v1
brio run f429 z --app test_st_dma2d_v1
```

## Bench findings

Measured on the STM32F429 of an STM32F429I-DISC1, the core and the bus at
180 MHz, over the same register writes: the pixels in the chip's own SRAM,
the bandwidth in the board's external memory, where a frame buffer lives.

**At reset** the clock gate is closed; opened, CR, ISR, OPFCCR and AMTCR
read 0.

**The four modes, byte for byte** over a 16x8 rectangle:

- **Register to memory** wrote 0x8012 3456 into all 128 words and
  nothing else.
- **Memory to memory** moved 128 words unchanged.
- **With the pixel format converter**, RGB565 into ARGB8888 is exact
  against 11.3.4's rule - each channel expanded by REPLICATING its
  most significant bits into the least, and an opaque alpha filled in
  where the source has none.
- **Blending** 0x80C0 4020 over 0xFF10 80F0 gave **0xFF68 5F87**, which
  is 11.3.11's formula to the last unit with its divisions rounded
  down.

**The alpha modes** on a source whose alpha is 0x80: replaced by a
field of 0x40 gives 0x40, multiplied by a field of 0x80 gives 0x40
(0x80 x 0x80 / 255), and the three colour channels are untouched in
both.

**An output in a narrower format is packed as table 59 says**: a fill
of ARGB8888 0xFFFF 8000 written as RGB565 landed as 0xFC00.

**The configuration error is real and it costs nothing.** A destination
address one byte off its 32-bit format, written through the resource's
own registers past the driver's refusal, raised CEIF at the START and
transferred nothing: TCIF stayed clear. That is why the driver's
refusals sit in front of the flag.

**The colour tables, both ways.** Sixteen entries written by the CPU
read back word for word while the engine is idle, and an L8 rectangle
converted through them is exact entry for entry. Then 256 entries
loaded by the ENGINE out of memory: the load started, CTCIF was raised
when it finished, and all 256 words read back exactly.

**THE BANDWIDTH, against a display controller on the same memory.** The
accelerator filling 256x256 ARGB8888 rectangles in the external memory
as fast as it can, while the display controller fetches a frame buffer
out of the same device at 65.3 Hz:

| displayed | fetched | fill | fill rate | total over the bus |
|-----------|---------|------|-----------|--------------------|
| one layer, 16 bpp | 10.0 MB/s | 39..40 px/us | 156..160 MB/s | 166..170 MB/s |
| one layer, 32 bpp | 20.1 MB/s | 36..37 px/us | 144..148 MB/s | 164..168 MB/s |
| two layers, 32 bpp | 40.1 MB/s | 30 px/us | 120 MB/s | 160 MB/s |

The total is the same in all three within six per cent: **this board's
memory delivers some 160 MB/s and the accelerator gets what the display
has not taken**, with the display served first and never starved (the
FIFO underrun flag stayed clear in every configuration). The ranges are
the spread over several runs, a pixel a microsecond, which is the
refresh landing differently against the fill. Those are this board's
numbers - the device's rate, a 16-bit bus at 90 MHz and its refresh -
and not the family's.

**The dead time throttles.** With 32 AHB cycles between accesses the
fill drops from 30 to **25 pixels a microsecond** under the heaviest
display load.

**A rectangle a frame keeps up.** A program that repaints a
32x32 block and a 240x40 strip once a frame did so for three seconds: 196
steps over 196 frames, with no underrun.

**THE TRAP, and it is the compiler's and not the silicon's.** A buffer
this engine writes must be `volatile` to the CPU. The accelerator's
destination address reaches it as a plain integer that nothing in the
program dereferences, so a compiler is entitled to answer a read out of
its own last store: a fill whose result printed as 0x0000 and compared
equal to 0xFC00 in the same function is what said so. So every buffer handed to the
engine is declared volatile.

## Not covered yet

Driver gaps, each with its reason:

- **A copy of 8-bit and 4-bit pixels.** Memory-to-memory moves them
  (11.3.11: the input format gives the width); `copy()` takes the
  destination as a `Dma2dOutput`, whose five formats have no such width, and
  refuses. An even number of 8-bit pixels is copied as half as many 16-bit
  ones, where the addresses allow.
- **A mode verb called while a colour table loads** answers true and starts
  nothing: only START in CR is asked. The program waits for its table first.

Implemented, not bench-verified:

- **Everything, in this form.** The driver, the suite and the STM32F4's table
  have run on the model alone. On a chip the suite's own letters judge them.
- **What the first measurements never exercised**: the 4-bit, alpha-only and
  24-bit formats, the background's table, a table of RGB888 entries, the
  watermark, suspend and abort, and the interrupts. The suite's letters `e` to
  `m` give them at its first run on a board.
