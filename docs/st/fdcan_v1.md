# FDCAN, version 1 of ST's block

This page is for a programmer who needs a CAN or CAN FD node: the bit timing
computed from the clock and the rate asked, frames put and read through FIFOs,
the filters, and the loop-back modes that let the whole thing run with no
transceiver and no second node. The block is a Bosch M_CAN core with a message
RAM of a fixed layout, version 1 of ST's FDCAN. The STM32G0B1 and STM32G0C1,
the STM32G4 and the STM32H5 carry it, and one driver, `brio/st/fdcan_v1.hpp`,
serves them all ([README.md](README.md) says what a version is and how its
description is proven). Section numbers on this page are RM0440's, the
STM32G4's manual: 44.3.4 here is 36.3.4 in RM0444, the STM32G0's, and 60.3.4
in RM0481, the STM32H5's.

What a chip decides around the block - which modules it has, their addresses,
the clock that feeds them, interrupt lines and pads - is on the family's page:
[the STM32G0's](../stm32g0/fdcan.md), [the STM32G4's](../stm32g4/fdcan.md) and
[the STM32H5's](../stm32h5/fdcan.md).

A program includes its family's `fdcan.hpp` and writes the names that header
gives: `Fdcan<n>` is a module, `FdcanPad<sel>` a pad handed to it. They are
aliases of this driver's `FdcanV1` and `FdcanV1Pad` over the family's table of
facts, and a program names neither the classes nor the table. The protocol's
arithmetic - the bit timing, the length coding, the frame's words - depends on
no chip and is there on a part that has no module too
([design/can.md](../design/can.md) is the vocabulary shared with the other CAN
controllers).

The suite below passes on an STM32H562. The findings that name an STM32G0B1
were measured there with the same verbs over the same registers.

The smallest use, one module in internal loop-back, accepting every standard
identifier and sending a frame to itself (the clock is the STM32G0B1's):

```cpp
using Can = brio::Fdcan<1>;
constexpr brio::FdcanConfig cfg{
    .nominal = *brio::fdcan_bit_timing_for(64'000'000, 500'000, 875),
    .mode = brio::FdcanMode::internal_loop_back,
    .standard_filters = 1,
};

bool can_up() {
    Can::bus_clock(true);
    Can::reset();                        // ONE reset for every module of the chip
    if (!Can::kernel_clock(brio::FdcanClock::pclk) || !Can::enter<cfg>()) {
        return false;                    // the clock does not run, or INIT did not cross
    }
    (void)Can::standard_filter(0, {brio::FdcanFilterType::classic,
                                   brio::FdcanFilterAction::store_fifo0, 0, 0});
    return Can::start();                 // INIT cleared, on the bus
}

bool greet() {
    brio::FdcanFrame out{.id = 0x123, .length = 2, .marker = 0x77};
    out.data[0] = 0xDE;
    out.data[1] = 0xAD;
    return Can::tx_put(out).has_value(); // the frame is copied: `out` may go
}

bool heard(brio::FdcanFrame& in) {
    return Can::rx_read(0, in);          // false while FIFO 0 is empty
}
```

What decides correctness even there:

- **One enable, one reset and one clock divider serve every module of the
  chip**, so a reset asked for through one takes the others' registers down
  with it: call `reset()` once, before the first `enter()`.
- **The bit timing is computed from the kernel clock's rate**, which the
  program states: the family's page says which clock that is, and
  `kernel_clock()` answers false for one that does not run.
- The module stays in its initialization state until `start()`, and the
  configuration is written there and nowhere else.
- On a real bus a transceiver comes first, then the two pads (`FdcanPad`,
  "How to use it"), with `FdcanMode::normal`.

## Documents of record

| Document | What it gives here |
|---|---|
| RM0440 Rev 9, chapter 44 (STM32G4) | the block; the section numbers of this page |
| RM0444 Rev 6, chapter 36 (STM32G0) | the same chapter, with two modules |
| RM0481 Rev 5, chapter 60 (STM32H5) | the same chapter, with one or two modules |
| ES0548 Rev 3, 2.13.1 and 2.13.2 (STM32G0B1/C1) | a desynchronization with edge filtering enabled; two messages of the transmit FIFO inverted |
| ES0621 Rev 3, 2.18.1 and 2.18.2 (STM32H523/H533) | the same two items |
| ES0683 Rev 1, 2.15.1 and 2.15.2 (STM32H543/H553) | the same two items |

Driver: `brio/st/fdcan_v1.hpp`, over the register description
`brio/st/regs/fdcan_v1.hpp`, which also describes the message RAM; the
family's names are in each family's `fdcan.hpp`. The protocol's error codes
come from `util/can.hpp`.

Test suite: `test/st/fdcan_v1_suite.hpp`, one for every chip that carries the
block ("The suite" below).

## What the silicon does

**One clock, one reset, one divider for all the modules.** Figure 663 draws
them inside one subsystem. The RCC has a single enable and a single reset for
them, and a single selector of the kernel clock, the one the bit times are
counted in. The divider of that clock, `FDCAN_CKDIV`, is a register of FDCAN1
alone and divides for everybody; "the clock divider must be modified before
configuring the other FDCAN instances" (44.4.37). `enter()` therefore does not
pulse the reset, `release()` leaves the clock gate open - closing it would
stop another module in the middle of a frame, so the program closes it with
`bus_clock(false)` when it has released them all - and `clock_divider()` writes
only while FDCAN1 is in its configuration state, whichever module asks.

**INIT and CCE are the whole configuration gate** (44.3.4). A protected
register is writable only with `CCCR.INIT` and `CCCR.CCE` both set, so every
configuring verb refuses outside that state and writes nothing. Three
consequences the chapter states and the driver follows: CCE can be set only
while INIT is set, and the block clears it when INIT is cleared; setting CCE
**resets eight status registers** and presets the timeout counter; `TXBAR` and
`TXBCR`, which request and cancel a transmission, are writable only with CCE
**clear**. INIT itself crosses into the kernel clock's domain, so
`init_mode()` writes it and then waits for it to read back (44.4.6's note),
bounded.

**The message RAM is a fixed map whose content at reset is undefined**
(44.3.6, figure 670). Each module has 212 words of its own:

| Byte offset | What | Elements |
|---|---|---|
| 0x000 | standard filters | 28 of one word |
| 0x070 | extended filters | 8 of two words |
| 0x0B0 | receive FIFO 0 | 3 of eighteen words |
| 0x188 | receive FIFO 1 | 3 of eighteen words |
| 0x260 | transmit event FIFO | 3 of two words |
| 0x278 | transmit buffers | 3 of eighteen words |

and the next module's map starts where this one ends, 0x350 bytes on. Nothing
in the silicon clears it, so `enter()` writes zero to the module's 212 words
first: a filter list left alone is whatever the last program put there. The
RAM is ordinary memory to the core. Reading an element out of turn is
therefore legal; **acknowledging** one out of turn is not (44.3.7).

**Two loop-back modes need no bus.** External loop-back (`TEST.LBCK` alone)
feeds the transmitter back to the receiver inside the chip, ignores
acknowledge errors and **still drives the transmit pad**. Internal loop-back
(LBCK with `CCCR.MON`) disconnects the receive pad and holds the transmit pad
recessive. `FDCAN_TEST` is writable only with `CCCR.TEST` set, and clearing
that bit returns the whole register to its reset value (44.4.4).

**With the delay compensated a sent bit is judged later than its own sample
point** (44.3.4). In the data phase of an FD frame a transmitter looks for its
own bits on the receive pad, and a transceiver may bring one back only after
the ordinary sample point has passed. With `transmitter_delay_compensation`
set the block measures the way round in every FD frame, at the falling edge
from FDF to res, and compares each bit at the **secondary sample point**, a
time after the bit's start: the delay measured plus `tdc_offset`, and at the
least `tdc_filter`. Both are counted in periods of the kernel clock after
CKDIV, the data prescaler not applied, and `status().tdcv` reads the sum. The
point has to lie inside the bit that comes back, so between the delay and the
delay plus one data bit: half a data bit is the manual's example of an offset.
A point past that end is compared with the next bit, which is a bit error in
every frame, and the frame is sent again for ever. A filter window, which
keeps a glitch in FDF from ending the measure early, moves the point as well
and has the same end. The manual asks for a sum of the delay and the offset
below six data bits, and holds it at 127 periods. INIT clears `status().tdcv`,
says 44.3.4; on an STM32H562RG it did after eight stops of sixteen, at the
second read, and after the others the old point was still there half a
millisecond later. It means something after an FD frame sent, and nothing
after `stop()`.

**A received element says less than its words hold.** Under a standard
identifier the eighteen low bits of the first word are leftovers, and with
ANMF set, no filter having matched, FIDX reads 0x3F (STM32H562RG). The driver
takes the identifier from its own bits, and `filter_index` means nothing when
`non_matching` is true.

**An FD frame is one bit longer in loop-back than the sum of its fields.** ISO
11898-1 lets the acknowledge slot of an FD frame be two bits long, and an
STM32H562RG takes both in the two loop-back modes, where no other node's
dominant bit is there to end it. What the slot lasts where another node answers
has not been measured. A classic frame has exactly its sum.

**With `disable_auto_retransmit` a frame that failed raises no cancellation
interrupt.** The block gives the request up after the one attempt: TXBCF has
its bit, nothing is pending, and a protocol error is flagged. `IR.TCF` stays
down even with the buffer's bit set by `tx_cancel_interrupts()` (STM32H562RG);
it rises for a cancellation asked with `tx_cancel()`. So a program learns of
the failure from `FdcanFlag::protocol_error_arbitration` or, in the data phase
of a frame with the rate switched, `FdcanFlag::protocol_error_data`, and then
from `tx_cancelled()`.

**The interrupt line is chosen by group, not by flag.** `FDCAN_ILS` has seven
bits, each naming a group of flags (44.4.17), so `interrupt_line()` speaks
groups and `fdcan_group_of()` says which group a flag belongs to.

## Types and verbs

The arithmetic, which depends on no chip:

- `FdcanBitTiming` holds a phase's timing **as the register does**, every
  field one less than the thing it counts, with `tq_per_bit()`,
  `sample_point_permille()` and `clocks_per_bit()` over it. A tq, or time
  quantum, is one period of the kernel clock divided by the prescaler.
  `fdcan_nominal_timing_valid()` checks the fields of NBTP and 44.4.7's window
  of 4 to 81 tq; `fdcan_data_timing_valid()` checks the narrower fields of
  DBTP and 44.3.4's floor of 4 tq.
- `fdcan_bit_timing_for(tq_hz, bit_hz, sample_permille)` and
  `fdcan_data_timing_for(...)` find one. **The rule is this driver's and not
  the chapter's**: the rate must come out exact, and among the prescalers that
  give an exact bit the smallest is taken, because it cuts the bit into the
  most quanta and so places the sample point best. The sample point goes to
  the nearest whole quantum, and the answer is empty when that lands more than
  1 % away. SJW is the second segment or 4 quanta, whichever is less.
- `fdcan_dlc_to_length()` and `fdcan_length_to_dlc()` are table 409 both ways.
  A length no code stands for, thirteen bytes for one, gives `0xFF`.
- `FdcanFrame` is the frame. Its `id` **is the natural identifier**, right
  aligned, 0 to 0x7FF standard and 0 to 0x1FFF_FFFF extended; the RAM keeps a
  standard one in bits 28 to 18 (table 412) and the driver shifts it, because
  the filters are written with the natural number. Its `length` is bytes and
  not the DLC; of a remote frame it is the length asked for, and no data come
  with it.
- `fdcan_encode_tx()`, `fdcan_decode_rx()`, `fdcan_decode_event()` and the two
  makers of filter words are `constexpr`.
- `FdcanConfig` is everything `enter()` writes, and `fdcan_config_valid()`
  every rule of the chapter about it. `Fdcan<n>::enter<cfg>()` is the same
  verb with the rules checked by the compiler.

The module, `Fdcan<n>`:

- **the subsystem**: `bus_clock()`, `reset()`, `kernel_clock()`,
  `clock_divider()`, `tq_hz()`;
- **the states**: `init_mode()`, `configuration()`, `configurable()`,
  `enter()`, `start()`, `stop()`, `release()`;
- **the timing**: `nominal_timing()`, `data_timing()`,
  `delay_compensation_offsets()`;
- **the modes**, one verb a bit: `bus_monitor()`, `restricted()`,
  `auto_retransmit()`, `test_mode()`, `fd_mode()`, `non_iso()`,
  `transmit_pause()`, `edge_filtering()`, `protocol_exception_disable()`; and
  `loop_back()`, `tx_pin()`, `rx_pin()`, `power_down()`,
  `power_down_acked()`;
- **the RAM**: `ram_word()`, `set_ram_word()`, `clear_ram()`,
  `ram_watchdog()`;
- **the filters**: `standard_filter()`, `extended_filter()`,
  `filter_lists()`, `non_matching()`, `reject_remote()`, `fifo_overwrite()`,
  `extended_mask()`, `high_priority()`;
- **receiving**: `rx_available()`, `rx_read()`, `rx_peek()`,
  `rx_acknowledge()`, `rx_read_overwrite()`;
- **transmitting**: `tx_put()`, `tx_put_buffer()`, `tx_request()`,
  `tx_cancel()` (for the queue: 44.3.6 does not intend a cancellation for the
  FIFO), `tx_pending()`, `tx_occurred()`, `tx_cancelled()`, the
  interrupt enables of each buffer, and the event FIFO's
  `events_available()` and `event_read()`;
- **the counters**: `timestamp()`, `timeout()` and their values;
- **the state of the bus**: `status()`, `error_counters()`;
- **the interrupts**: `flags()`, `clear_flags()`, `interrupts()`,
  `interrupt_line()`, `interrupt_lines()`, and the two bodies `isr0()` and
  `isr1()`.

**Two registers destroy what they report when read**: PSR sets LEC and DLEC to
7 and clears RESI, RBRS, REDL and PXE; ECR clears CEL. So `status()` and
`error_counters()` read each of them exactly once and hand back the whole
picture, and no verb reads one field of either.

**What waits.** `init_mode()`, and so `enter()`, `start()`, `stop()` and
`release()`, wait for INIT to cross, at most `sync_spins` reads of the
register, and answer false when it does not. Every other verb returns at once.

**`tx_put()` answers empty for two passing reasons**: the three buffers are
taken, or the request before it has not been taken yet. A request written while
the block scans its buffers for the next frame stays in TXBAR until the scan
ends, and until then the put index names the buffer of that request (44.4.27,
44.4.29): a second frame written there would replace the first. Either way a
frame is pending, so the program asks again, at once or when a transmission
completes.

**An extended filter is two words**, and a module on the bus may be given a new
one: `extended_filter()` switches the element off while it writes the second.
The list of standard filters is one word an element and needs no such care.

**`enter()` withdraws a clock stop** that `power_down()` asked for and nobody
took back, which would keep INIT set, and **`release()` puts every interrupt group
back on line 0**.

**What a handler may touch.** CCCR, IE and ILS are read, modified and written
back, so configure from the main loop, before the interrupts run. The flags,
the acknowledge registers and the FIFOs are safe from a handler, each FIFO
read from one place alone.

**No active object is built.** A CAN bus object that owned the module is
absent for the reasons [design/can.md](../design/can.md) gives. `FdcanFrame`
is this block's own superset of the shared classic frame.

## How to use it

On a real bus, hand the two pads over first and choose `FdcanMode::normal`.
The alternate function numbers are the family's, on its page; these are the
STM32G0B1's:

```cpp
void can_pads() {
    brio::FdcanPad<brio::PinSel{'B', 8, brio::PinFunction::af3}>::claim_rx();
    brio::FdcanPad<brio::PinSel{'B', 9, brio::PinFunction::af3}>::claim_tx();
}
```

CAN FD with the rate switched for the data is two more fields, and two flags
in each frame:

```cpp
constexpr brio::FdcanConfig fd{
    .nominal = *brio::fdcan_bit_timing_for(64'000'000, 500'000, 875),
    .data = *brio::fdcan_data_timing_for(64'000'000, 2'000'000, 875),
    .fd = brio::FdcanFd::on_with_bit_rate_switch,
    .standard_filters = 1,
};
constexpr brio::FdcanFrame long_one{.id = 0x321, .length = 64, .fd = true, .bit_rate_switch = true};
```

A handler reads what arrived. Each body returns the flags it served, enabled
and on its line, and has cleared them; 0 means the interrupt was another's:

```cpp
void can_listen() {
    (void)Can::interrupts(brio::FdcanFlag::rx_fifo0_new, true);
    Can::interrupt_lines(true, false);   // line 0, where every group is after a reset
    brio::Nvic::enable(Can::irq0());
}

extern "C" void TIM16_FDCAN_IT0_IRQHandler() {
    if ((Can::isr0() & brio::FdcanFlag::rx_fifo0_new) != 0) {
        brio::FdcanFrame in;
        while (Can::rx_read(0, in)) {
            // post what the frame says to the active object it is for
        }
    }
}
```

The vector's name is the family's, and on the STM32G0 it is shared: its page
says with what.

## The suite

One suite judges the driver for every chip that carries the block,
`test/st/fdcan_v1_suite.hpp`. It is written against the block's description,
the manual's and the registers', and asks nothing of the core that runs it: at
most three frames are requested together and three wait in a FIFO until they
are read. A frame's length is judged by the block's own timestamps, exactly,
against the number of bits the standard's stuffing rule gives it, and one
more for an FD frame's acknowledge slot.
**It passes on the block's model and, one module in loop-back, on an
STM32H562.**

A letter is one group of verdicts, and on a board one command key of the
console:

| Letter | What it judges |
|---|---|
| `a` | every module, no frame: the reset values, every writable bit, the 212 words of the message RAM, `clear_ram()` |
| `b` | the bits each verb writes and takes back, the getters, what is refused with INIT or CCE clear, arguments past their field, `enter()` whole and undone |
| `c` | INIT and CCE: the handshake, the eight registers that setting CCE resets, requests refused under CCE |
| `d` | the bit timing: every rate the search finds against NBTP and DBTP, and the bit's length on the timestamp counter |
| `e` | classic frames: lengths 0 to 8, every bit of both identifiers, remote frames, the words of the elements, the event and its marker |
| `f` | CAN FD: every length to 64 bytes with the rate switched and not, the flags, the format of Bosch's V1.0, the delay compensation with its point inside the bit |
| `g` | how long a frame is, bit by bit, classic and FD, with its stuffing; the one bit more of an FD frame in loop-back; the two bits of the transmit pause |
| `h` | the filters: range, two identifiers, mask, reject, the first match, the lists' lengths, the frames nothing matches, remote frames, the extended mask, a priority match |
| `i` | the receive FIFOs: full, lost, overwritten, read out of turn |
| `j` | the transmit buffers as a FIFO and as a queue, cancellation before and on the wire, the event FIFO, the completion flag; it prints TXBAR after each of three requests, and the time from TXBTO to TXEFS |
| `k` | the timestamp counter, its prescaler and its wrap; the timeout counter in its four modes; it prints whether the continuous one starts again |
| `l` | fifteen flags on the two lines, group by group, each cleared alone |
| `m` | errors on a line that answers nothing: stuck dominant, bus off and the way back, one attempt and the flags it raises, the error log |
| `n` | the test register's two modes, the pads' levels, external loop-back on the pad, the modes that send nothing |
| `o` | power-down, idle and with three frames pending; `release()`, and `enter()` after it |
| `p` | what the modules share: the divider, the reset, two in loop-back at once, one released beside the other |
| `q` | two nodes on one wire: frames both ways, arbitration to the last bit |
| `r` | two nodes that disagree: a frame with no answer, a passive sender, a listener, an FD frame at a classic node, the two FD formats |

**No wire is needed for `a` to `p`.** In internal loop-back a node hears its
own frames inside the chip. The errors of letter `m` need a line that answers
nothing, and the receive pad's own pull is one: up, it is recessive for ever;
down, it is stuck dominant. So nothing may be connected to that pad, which every
board's table of wires (`test/st/nets_<family>.hpp`) keeps bare.

**The letters `q` and `r` need two modules on one wire**: their four pads
joined by jumpers, the transmit pads open drain and a pull-up on the wire,
which is a bus with no transceiver, at a rate the pull-up can carry. No
board's program names such a wire, so the two letters run on the PC alone.

**On a PC** the model of the block (`brio/host/sim_fdcan_v1.hpp`) is a node
that puts real frames on a simulated wire bit by bit, stuffed and with their
checksums, arbitrates, acknowledges and destroys other nodes' frames. It is
written from the manual, from ISO 11898-1's frame where the manual leaves that
to it, and from the findings below where both are silent. The suite runs on it
at six core speeds, from a register access a cycle to one every two hundred,
and the model lists each rule of the manual the driver breaks on the way: one
is a failure. Beside the letters the program stages what no board can: a node
that sends its frame wrong, a disturbance at every bit of a frame, a message
RAM that does not answer, a kernel clock that does not run, a secondary sample
point outside its bit, a Tx scan that lasts. What this proves
is the driver against the description, not the silicon. Two things the block
changes on one occasion, such as TXBTO and the event FIFO, come some kernel
clocks apart in the model, because the manual orders neither, and the letters
leave a bit time between them.

The suite's own strength was measured by breaking the driver on purpose: of 131
changes, each in a place a person gets wrong, the suite and those cases tell
129, and the other two change no frame and no answer.

```bash
(cd test && cmake --preset host && cmake --build --preset host --target test_st_fdcan_v1)
build-cmake/host/test_st_fdcan_v1
```

**On a board** the suite is the application `test_st_fdcan_v1` of the family's
project, and its source names the two pads and the kernel clock. `brio flash`
writes it, and `brio run <board> z` runs every letter and counts the verdicts.

**What it leaves out**: the rate and the frame on a pad seen by another
instrument; the timestamp taken from TIM3 and the registers through a Stop,
which are the family's; the errata; a transceiver and a second chip; what an
operation costs the core.

## Bench findings

Measured on an STM32G0B1 at 64 MHz, the kernel clock its PCLK, with nothing
attached: PC4 the receive pad and PC5 the transmit pad. The rest of this
section is that chip's word, unless a line names another. Three instruments read it: the transmit pad under `TEST.TX = 01`
counted by a timer with no core in the loop, the core polling the pad, and the
internal timestamp counter, which counts once a bit time whether or not
anything is on the bus.

### The registers

**The registers answer through a closed clock gate and take no write.** With
the enable clear after a reset, CREL reads 0x32141218, ENDN 0x87654321, CCCR 1
and NBTP 0x06000A03, their reset values. A store made then lands nowhere and
is not replayed when the clock returns.

**One reset for all**: NBTP written on FDCAN1, then `Fdcan<2>::reset()`, and
FDCAN1's NBTP is back at its reset value.

**CKDIV opens with FDCAN1's CCE.** A divider written through FDCAN1 is read
back by FDCAN2; the same write made with FDCAN2 in its configuration state and
FDCAN1 out of it does not land. 44.4.37 gates the write on "the CCE bit" and
does not say whose.

**INIT reads back within 79 cycles of the core**, 1.2 us, over eight
transitions up and down.

**What setting CCE resets**, after a session that left something in each:
HPMS, RXF0S, RXF1S, TXBTO and TXEFS read their reset values, and TOCV is
preset to TOCC.TOP.

**The filter lists' lengths are clamped in the register**: LSS written 31 by
hand reads back 28. The driver refuses 31, because a program that asks for it
is wrong and a silent clamp hides it.

**TXBC has one bit**: written with all ones it reads 0x01000000. The area of
three buffers is either a FIFO or a queue, and a dedicated buffer cannot be
declared.

### The rate

**Counted on the pad**: 125, 250, 500 kbit/s and 1 Mbit/s asked, 125000,
250000, 500000 and 1000050 bit/s measured, both clocks being one PLL. With
CKDIV at 2 and at 4 the same NBTP gives 250000 and 125000. The reset value of
NBTP gives 4000400 bit/s here; 44.4.7's note prices it at 3 Mbit/s from
48 MHz.

**What `TEST.TX = 01` puts on the pad is a strobe, not a level**: the pad is
high for one part in a thousand of a bit of 8 us and fifteen of one of 1 us.
There is one edge a bit time, which is what a counter wants, and the duty says
nothing of where the sample point is.

### Frames in loop-back

**Every length is exact**, classic and FD, with both identifiers; a remote
frame arrives with its identifier and no data, and nothing answers it.

**The completion flag is gated by TXBTIE, and 44.4.15 does not say so.** The
same transmission leaves IR at 0x601 with the buffer's bit of TXBTIE clear and
at 0x681 with it set. TXBTIE resets to zero, so a program that waits for
`IR.TC` out of the box waits for ever, while TXBTO and the event FIFO report
the transmission either way.

**Internal loop-back touches no pad**: the transmit pad did not move through
twenty frames, and the receive pad held dominant changed nothing.

**External loop-back puts the frame on the pad**: a standard frame of eight
bytes spans 100 bit times from the start of frame to its last edge, 98 bits to
the end of the checksum before stuffing.

**Sixty-four bytes really are carried.** 44.3.4 says that with more than eight
bytes "the first eight bytes are transmitted as configured while the remaining
part of the data field is padded with 0xCC". It does not describe this block:
sixty-four distinct bytes came back exact and none of them was 0xCC.

**The switch of the rate shows as time**: the same frame of 64 bytes takes
322, 178 and 107 us with the data at 2, 4 and 8 Mbit/s and the rest at
500 kbit/s.

**The delay inside the loop is 2 quanta**: with TDCO = 16 PSR.TDCV reads 18.
The data bit had 16 quanta too, and the frame came back whole, so a point a
whole bit past the delay counted still meets its own bit. The filter window was
0.

**An FD frame at one rate lasts one bit more than its fields** (STM32H562RG,
both loop-backs): 20 frames of 0 to 64 bytes with either identifier, 64 bit
times from one start of frame to the next for 63 at the shortest and 702 for
701 at the longest. Classic frames last exactly their sum.

**The words of an element** (STM32H562RG): a standard frame 0x2C3 of six bytes
that no filter matched left R0 at 0x0B0C0586, which is 0x2C3 in bits 28 to 18
and leftovers below, and 0xBF06 in the upper half of R1. The event's first word
was 0x0B0C0000.

### Filters and FIFOs

**A filter changed while the node is on the bus acts on the next frame**: the
RAM is not a protected register, so what is accepted changes with no INIT.

**A full FIFO, blocking**: the fourth frame is discarded, RF0F and RF0L both
raised. **Overwriting**: the fourth takes the oldest one's place, both indices
move on, three are held, and **RF0L is not raised**. A message lost and a
message overwritten are different events.

**44.3.6's safe read of an overwriting FIFO costs one more message.** Starting
at the get index plus one while the FIFO is full, as the chapter requires,
skips the oldest, and acknowledging the one that was read carries the index
past it: two elements come back where three were stored.

**The order of transmission.** Three frames with descending identifiers
requested in one write leave as buffers 0, 1, 2 from a FIFO and 2, 1, 0 from a
queue. In queue mode TFFL and TFGI read zero (44.4.27's footnote), so a
queue's room is `tx_full()` and not `tx_free()`.

**Cancellation.** Before its turn a request is dropped: TXBCF set, TXBTO not.
Already on the wire it is finished: both are set and the event is of type 2,
"transmission in spite of cancellation". The event FIFO holds three, and a
fourth event is lost with TEFF and TEFL up.

**`CCCR.TXP` is two bit times exactly**: frames back to back start 51 bit
times apart without it and 53 with it.

### The counters

**The timestamp counter runs on the bit clock, not on traffic**: 10000 counts
in 20 ms of an idle bus at 500 kbit/s, 625 with the prescaler at 16, and the
wrap after 2097151 us against 65536 times 16 bits, 2097152 us. With TSS at 2
the register is TIM3's counter, and an element carries that counter at its
start of frame.

**The timeout counter** ran out after 1999 us against 1000 bits, 2000 us.
Under a FIFO it waits, preset, for the first element.

### The errors, with no other node

**On its own pull-up the receive pad is a recessive bus.** The node reports
that it is synchronizing when INIT is cleared and idle within 500 us. Then
every dominant bit it sends reads back recessive: the last error is
`FdcanError::bit_dominant`, the transmit counter climbs by eights, since the error flag fails the
same way, and the node is off the bus after 846 us at 500 kbit/s with EW, EP
and BO raised and INIT set by the block.

**The way back from bus off takes 1421 bit times.** Figure 669 says 128
sequences of eleven recessive bits, 1408; 44.4.13's note says 129, 1419, and
the measurement agrees with the note. Both counters start again at zero.

**A line stuck dominant is a wait, not an error.** The node never sees the
eleven recessive bits that end its integration: it goes on synchronizing, the
request stays pending for ever and no counter moves.

**With no retransmission there is one attempt**, cancelled in TXBCF, and it
costs 136 of the transmit counter, because the node's own active error flag
fails too until it is passive at 128. On an STM32H562RG, with the three bits of
TXBCIE set, IR then reads 0x260200: a protocol error in the arbitration phase,
error warning, error passive and the FIFO empty, and no TCF.

**A restricted node sends nothing.** 44.3.4 says so and 44.4.6's words for ASM
say the opposite; not one edge left the pad and the request stayed pending.

**A monitoring node does not even take the request**: TXBRP is held in reset,
as 44.3.4 says.

### Power-down

An idle node acknowledges at once, and the block sets INIT, which stays set
when the request is withdrawn. With a frame on the wire the acknowledge waits
for its end, 251 us. Through the STM32G0's Stop 1 the registers and the
message RAM keep every bit; the block itself does nothing there and wakes
nothing.

## Errata

- **Desynchronization with edge filtering enabled** (ES0548 2.13.1, ES0621
  2.18.1, ES0683 2.15.1). With `CCCR.EFBI` set, a falling edge that coincides
  with the end of the integration can cost the first bit of a CAN FD frame,
  which is then refused and sent again. The sheets' answer is to leave the bit
  clear, as it is after a reset, or to wait for the repetition; the verb
  `edge_filtering()` says so. Staged on the STM32G0B1 with 1500 FD frames in
  loop-back, it did not show, and a loop-back whose receive pad is
  disconnected may never offer the coincidence.
- **Messages of the transmit FIFO inverted** (ES0548 2.13.2, ES0621 2.18.2,
  ES0683 2.15.2). It needs a dedicated transmit buffer beside the FIFO, which
  this block cannot declare ("TXBC has one bit" above).

## Not covered yet

**Driver gaps:**

- **No active object** for the bus ([design/can.md](../design/can.md)).
- **The interrupt body computes the flags of its line at every interrupt**, a
  loop over twenty-four bits. The mask could be kept when `interrupt_line()`
  writes it.

**Implemented but not bench-verified:**

- **Everything that needs a second node**: arbitration, a real acknowledge, a
  foreign frame through the filters, the frame of an error passive sender, the
  two FD formats that disagree. The model has them (letters `q` and `r`).
- **The RAM watchdog's fault, `IR.MRAF` and the restricted operation it
  enters, the reserved address flag, the protocol exception**: only the model
  stages the first, the second and the last.
- **`TDCF`**, the filter window of the delay compensation, whose subject is a
  glitch in a real transceiver's loop.
- **Where the secondary sample point falls**: `tdc_offset` and `tdc_filter` are
  checked against their fields alone, since the right place depends on the
  transceiver's delay.
- **A request made while a Tx scan runs**, and so `tx_put()` refused for it:
  only the model stages it. The manual gives no length for a scan, and three
  `tx_put()` in a row passed on the STM32G0B1.
- **Whether the timeout counter starts again in the continuous mode**: 44.3.4
  says that it does and 44.4.11 that it stops. No second period was measured.
- **Timestamps in CAN FD**: 44.4.8 warns that the internal counter is no
  constant time base when the bit time changes inside the frame.
- **The cost of a frame**: no operation's cycles were measured.
