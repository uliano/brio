# bxCAN, ST's classic CAN controller

This page is for a programmer who needs a node on a classic CAN bus: the bit
timing computed from the clock and the rate asked, frames put in three
transmit mailboxes and read from two receive FIFOs, twenty-eight filter banks,
and the loop-back mode that lets the whole thing run with no transceiver and
no second node. The block is ST's bxCAN ("basic extended CAN"), which the
STM32F4 carries, and its driver is `brio/st/bxcan.hpp` ([README.md](README.md)
says what a version is and how its description is proven). It sends no CAN FD
frame; that is another block ([fdcan_v1.md](fdcan_v1.md)). Section numbers on
this page are RM0090's, the manual of the STM32F405 to STM32F439: 32.7.4 here
is 30.7.4 in RM0390, the STM32F446's, and the text is the same.

What a chip decides around the block - which instances it has, their
addresses, clock gates, interrupt lines, pads and errata - is on the family's
page: [the STM32F4's](../stm32f4/can.md).

A program includes its family's `can.hpp` and writes the names that header
gives: `Can<n>` is an instance, `CanPins` its two pads. They are aliases of
this driver's `Bxcan` and `BxcanPins` over the family's table of facts, and a
program names neither the classes nor the table. The frame, the bit timing and
the error codes are the CAN vocabulary every controller in brio shares
(`brio/util/can.hpp`, [design/can.md](../design/can.md)); that page also says
why there is no active object over the bus. A program sends and receives with
the functions below, from an active object of its own or from its interrupt
handlers.

**This driver has not run on silicon in this form.** The findings below were
measured on an STM32F446 and an STM32F469 with the same verbs over the same
registers; the suite has run on the block's model.

The smallest use, a node on a bus at 500 kbit/s through a transceiver, on an
STM32F446:

```cpp
using Bus = brio::Can<1>;
constexpr brio::CanPins pads{.rx = {'A', 11, brio::PinFunction::af9},
                             .tx = {'A', 12, brio::PinFunction::af9}};
constexpr auto timing = brio::can_timing_for(brio::apb_hz(clock, false), 500'000);
static_assert(brio::can_timing_valid(timing), "no exact 500 kbit/s from this bus clock");

bool can_up() {   // after the clock's init()
    Bus::clock(true);                                    // the registers answer
    Bus::filter_clock(true);                             // and those of the filters
    Bus::claim_pads<pads>();
    if (!Bus::init_mode(true)) {                         // out of sleep, off the bus
        return false;
    }
    (void)Bus::options({.auto_bus_off = true});
    (void)Bus::timing(timing);
    (void)Bus::filter_init(true);
    (void)Bus::filter(brio::can_filter_accept_all(0));   // bank 0: every frame to FIFO 0
    (void)Bus::filter_init(false);
    return Bus::start();                                 // false: the line is held dominant
}
```

Three things decide whether that works.

- **The bit time comes from the clock's type**, not from the hardware: the
  clock task must have run before `can_up()`, or the node sends at another
  rate and nothing refuses it.
- **Leaving initialization costs eleven recessive bits on the receive pad**,
  in loop-back too. With no transceiver and no pull-up the pad may read
  dominant, and `start()` answers false.
- **With no filter in use no frame is received.** A frame that no active bank
  admits is dropped by the hardware without a sign.

## Documents of record

- RM0090 Rev 22 chapter 32, and RM0390 Rev 6 chapter 30, the same text for the
  STM32F446.
- ISO 11898-1 for the frame, its stuffing and its checksum, and for the rules
  the error counters move by, which 32.7.6 leaves to the standard.
- `brio/st/regs/bxcan.hpp`: the registers, held bit by bit against ST's device
  headers and SVD files by `test/st_registers/versions/bxcan.py`.

## What the silicon does

**Three modes, each a request with an acknowledge** (32.4). INRQ and SLEEP in
MCR ask for initialization and sleep; INAK and SLAK in MSR say that the block
has arrived, after the frame on the bus has ended. The state after a reset is
sleep. Leaving either mode takes eleven consecutive recessive bits. A request
to send made in initialization mode is kept and served once the node is on the
bus.

**The bit time is counted in periods of the bus clock** (32.7.7). A quantum is
BRP of them, a bit 1 + TS1 + TS2 quanta, and the level is read after the first
1 + TS1. BTR, which holds the three with the two test modes, can be written in
initialization mode only (32.9.1). `can_timing_for()` searches the whole space
when the program is compiled for a timing that gives the rate exactly, and
returns an empty one when there is none.

**Two test modes, alone or together** (32.5). In loop-back the node receives
its own frames through an inner path and asks for no acknowledge; its frames
still go out on the transmit pad. In silent mode the node receives and never
drives a dominant bit, so it cannot send: a request waits. With both, a node
tests itself with its transmit pad quiet.

**Three transmit mailboxes, two orders** (32.7.1). With several frames waiting
the block sends the lowest identifier first and, of equal ones, the lowest
mailbox; with `tx_fifo_priority` it sends them in the order they were asked
for. A mailbox can be written only while it is empty. RQCP says that a request
is over, and TXOK, ALST and TERR how; clearing RQCP clears the four.

**Two receive FIFOs three frames deep** (32.7.3). FMP counts the frames that
wait, FULL says that there are three, FOVR that a fourth came and one was
lost: the newest in the FIFO, which the fourth replaces, or with `fifo_locked`
the fourth itself. Each frame must be released before the next can be read.

**The filter banks** (32.7.4). A bank is one 32-bit filter or two of 16 bits,
each an identifier and a mask, or a list of identifiers to match exactly (two
of 32 bits, four of 16), and belongs to one FIFO. When several filters match a
frame, 32 bits go before 16, a list before a mask, and then the lower number.
**The match index a frame carries is a filter's number, not a bank's**: the
filters of each FIFO are numbered on their own, in the order of the banks, and
those of a bank that is not in use are counted too. So taking a bank out of
use moves no number; giving a bank another scale, mode or FIFO moves those of
the banks after it.

**When a bank can be written** (32.9.1). Its scale, mode and FIFO only with
FMR.FINIT set, and while FINIT stands nothing is received. Its two values with
the bank out of use as well.

**Two instances can share the banks** (32.7.4). The registers are then the
first instance's: FMR.CAN2SB is the bank where the second one's share begins,
14 after a reset, and the second filters only while the first one's clock is
on. The second numbers its own filters from zero.

**The error counters** (32.7.6). A node is error passive when TEC or REC has
passed 127 and off the bus when TEC has passed 255; ESR holds the low eight
bits of TEC. The way back is 128 times eleven recessive bits, begun by the
hardware with `auto_bus_off` and otherwise when the software sets and clears
INRQ, which is `request_bus_off_recovery()`. LEC names the last error.

**Four interrupt lines an instance** (32.8): the three mailboxes together,
each FIFO, and the status changes, which carry the errors, the wake-up and the
acknowledge of sleep.

**The time-triggered mode** (32.7.2) gives each received frame the time of its
first bit, on a counter of bit times. Its time stamps are `CanFrame`'s
`timestamp`, which means nothing without the mode, and the mode works only
where the chip's errata allow it: `time_triggered_supported()` says so.

## Types and verbs

The vocabulary depends on no instance and is there on a part with no
controller too:

| Name | Meaning |
|---|---|
| `CanFrame`, `can_frame_valid()` | a message: `id`, `extended`, `remote`, `length` in bytes, `data`; a received one has `filter_index` and `timestamp` too |
| `CanTiming`, `can_timing_limits` | the bit time as numbers one counts: `brp` 1 to 1024, `ts1` 1 to 16, `ts2` 1 to 8, `sjw` 1 to 4 |
| `can_timing_for(pclk, rate, sample)` | the search: the exact rate, the sample point as near as it goes to `sample`, in thousandths (875 unless named) |
| `can_timing_valid()`, `can_bitrate_of()`, `can_sample_point_of()` | whether a timing fits, and what it gives |
| `CanFilter`, `CanFilterScale`, `CanFilterMode` | one bank, whole |
| `can_filter32()`, `can_filter32_flags_mask()`, `can_filter16()`, `can_filter16_pair()`, `can_filter_accept_all()` | the words of a bank (figure 342) |
| `CanOptions` | the behaviour bits of MCR; the defaults are the reset's |
| `CanTxResult` | how a request ended: `completed`, `ok`, `arbitration_lost`, `error` |
| `CanInterrupt` | the enables of IER |
| `CanPins`, `can_pins_valid()` | the two pads, each with its alternate function |

`Can<n>`:

| Purpose | Verbs |
|---|---|
| what it is | `instance`, `filter_master`, `filter_banks`, `time_triggered_supported()`, `tx_irq()`, `rx_irq(fifo)`, `sce_irq()` |
| clocks and reset | `clock()`, `filter_clock()`, `reset_block()`, `master_reset()`, `release_instance()` |
| pads | `claim_pads<pins>(pull, speed)`, `claim_rx_pad<pin>(pull)` |
| modes | `init_mode(on)`, `start()`, `sleep(on)`, `in_init()`, `in_sleep()`, `in_normal()` |
| configuration | `options(...)`, `options()`, `timing(t, loopback, silent)`, `timing()`, `loopback()`, `silent()` |
| sending | `transmit(frame)`, `result(mb)`, `clear_result(mb)`, `abort(mb)`, `free_mailboxes()`, `mailbox_empty(mb)`, `next_mailbox()`, `lowest_priority(mb)` |
| receiving | `pending(fifo)`, `receive(fifo)`, `peek(fifo)`, `release(fifo)`, `full(fifo)`, `overrun(fifo)`, `clear_full(fifo)`, `clear_overrun(fifo)` |
| filters | `filter_init(on)`, `filter_initializing()`, `filter(bank)`, `filter(CanFilter)`, `filter_active(...)`, `filters_off()`, `start_bank(...)`, `first_bank()`, `bank_limit()`, `bank_ok(bank)` |
| errors | `error_state()`, `error_counters()`, `last_error()`, `mark_error()`, `tec()`, `rec()`, `error_warning()`, `error_passive()`, `bus_off()`, `request_bus_off_recovery()` |
| state | `rx_level()`, `last_sample()`, `receiving()`, `transmitting()`, `error_flag()`, `wakeup_flag()`, `sleep_ack_flag()` and a `clear_` for each |
| interrupts | `interrupt(which, on)`, `interrupt(which)`, `interrupts_off()`; the bodies `tx_isr()`, `rx_isr(fifo)`, `sce_isr()` |

**What waits.** `init_mode()`, `start()`, `sleep()` and
`request_bus_off_recovery()` wait for the block's acknowledge, 200 000 reads
of MSR at the most, and answer false after that; the mode asked for still
comes when the line allows it, and `in_normal()` and its siblings say when.
Nothing else waits, and `transmit()` copies the frame, so the caller's own is
free when it returns.

**What is refused**, with nothing written: a frame with too wide an identifier
or more than eight bytes; `timing()` outside initialization mode, or a timing
that does not fit; options with the time-triggered mode where it does not
work; a mailbox, a FIFO or a bank that is not the instance's; `start_bank()`
with FINIT clear; and `filter()` with FINIT clear when the bank does not
already have the scale, the mode and the FIFO asked for. **`filter()`'s answer
matters**: a bank refused is a bank that filters as before.

**Who may call what.** No verb masks interrupts or takes a lock. The
configuring verbs write registers that several of them share, so one context
configures an instance; with two instances that share their banks, one context
writes the filters of both. `transmit()` from two contexts could take the same
mailbox twice: send from one.

## How to use it

Sending, and learning how it ended:

```cpp
brio::CanFrame out{.id = 0x123, .length = 2};
out.data[0] = 0xA5;
out.data[1] = 0x5A;
if (const auto mb = Bus::transmit(out)) {     // nothing: three frames wait already
    // later
    const brio::CanTxResult r = Bus::result(*mb);
    if (r.completed) {
        // r.ok: sent and acknowledged
        (void)Bus::clear_result(*mb);
    }
}
```

Receiving, whatever has come:

```cpp
while (const auto in = Bus::receive(0)) {     // taken out of the FIFO
    handle(*in);
}
```

A self-test with nothing attached. The receive pad's pull-up is the recessive
line that `start()` waits for:

```cpp
Bus::clock(true);
Bus::filter_clock(true);
Bus::claim_rx_pad<pads.rx>(brio::PinPull::up);
(void)Bus::init_mode(true);
(void)Bus::timing(timing, /*loopback=*/true, /*silent=*/true);
(void)Bus::filter_init(true);
(void)Bus::filter(brio::can_filter_accept_all(0));
(void)Bus::filter_init(false);
(void)Bus::start();                           // what is sent comes back
```

Filters, in their window:

```cpp
(void)Bus::filter_init(true);                 // nothing is received from here
// a 32-bit mask: the identifiers 0x240 to 0x24F, standard data frames alone
(void)Bus::filter({.bank = 0, .scale = brio::CanFilterScale::single32,
                   .mode = brio::CanFilterMode::mask, .fifo = 0,
                   .r1 = brio::can_filter32(0x240, false, false),
                   .r2 = brio::can_filter32(0x7F0, false, false) |
                         brio::can_filter32_flags_mask(true, true)});
// four exact identifiers in one bank
(void)Bus::filter({.bank = 1, .scale = brio::CanFilterScale::dual16,
                   .mode = brio::CanFilterMode::list, .fifo = 1,
                   .r1 = brio::can_filter16_pair(brio::can_filter16(0x401, false, false),
                                                 brio::can_filter16(0x402, false, false)),
                   .r2 = brio::can_filter16_pair(brio::can_filter16(0x403, false, false),
                                                 brio::can_filter16(0x404, false, false))});
(void)Bus::filter_init(false);                // and received again
```

The second of two instances that share their banks:

```cpp
using Second = brio::Can<2>;
Second::clock(true);
Second::filter_clock(true);                   // the first one's gate: the banks are there
(void)Second::filter_init(true);              // stops reception on both
(void)Second::start_bank(14);                 // banks 14 and up are the second's
(void)Second::filter(brio::can_filter_accept_all(14));
(void)Second::filter_init(false);
```

By interrupts. The program binds the vectors its family's page names; each
calls one body, which reads what happened and clears it, so that the handler
is not entered again for it:

```cpp
Bus::interrupt(brio::CanInterrupt::fifo0_pending, true);
Bus::interrupt(brio::CanInterrupt::bus_off, true);
Bus::interrupt(brio::CanInterrupt::error, true);      // no error interrupt without it
brio::Nvic::enable(Bus::rx_irq(0));
brio::Nvic::enable(Bus::sce_irq());

// in the handler of FIFO 0
const auto e = Bus::rx_isr(0);
for (uint8_t i = 0; i < e.pending; ++i) {             // the line stays raised until they are taken
    if (const auto in = Bus::receive(0)) { keep(*in); }
}
// in the handler of the status changes
const auto s = Bus::sce_isr();                        // s.bus_off, s.last_error, s.tec ...
```

## The suite

One suite judges the driver for every chip that carries the block,
`test/st/bxcan_suite.hpp`. It is written against the block's description, the
manual's and the registers', and asks nothing of the core that runs it: at
most three frames are requested together and three wait in a FIFO until they
are read. A frame's length is counted between the ends of two frames sent one
after the other, and held against the number of bits the standard's stuffing
rule gives it. **No board has run it: it has run on the block's model only.**

A letter is one group of verdicts, and on a board one command key of the
console:

| Letter | What it judges |
|---|---|
| `a` | every instance's registers: the reset values, every writable bit of MCR, IER, BTR, the mailboxes and the banks |
| `b` | what each verb writes and reads back, and everything that is refused |
| `c` | the modes: eleven recessive bits out of initialization and out of sleep, a line held dominant, a mode asked for during a frame, the wake-up by an edge with `auto_wakeup` and without, the master reset |
| `d` | the bit timing: a frame's length at every rate the search finds from 3 Mbit/s to 10 kbit/s, and at the ends of each field |
| `e` | frames of every length, both identifiers bit by bit, remote frames, the words of the mailboxes |
| `f` | how long a frame is, bit by bit, with its stuffing |
| `g` | the filters: the four shapes, both flags, the match index of the manual's own example, the order of priority, the window |
| `h` | the transmit mailboxes: two orders, ties, abort before the wire and on it |
| `i` | both receive FIFOs: full, overrun, the two policies |
| `j` | the four lines, source by source, each cleared by its body; it prints how often the status line was entered on the way to bus-off, and TEC at the last |
| `k` | silent mode, a request that waits through a change of mode, the transmit pad in loop-back with silent mode and without |
| `l` | errors on a line that answers nothing: bus-off and the time it takes, both ways back, one attempt and no more |
| `m` | the time stamps, where the mode works |
| `n` | the second instance: the split of the banks, the second at work while the first sleeps, both in loop-back at once, the resets |
| `o` | two nodes on one wire: frames both ways, arbitration to the last bit, the loser with `no_retransmit` |
| `p` | a node alone, a node that only listens |

**No wire is needed for `a` to `n`.** In loop-back a node hears its own frames
inside the chip. Where a letter needs a line, the receive pad's own pull is
one: up, it is recessive for ever and answers nothing; down, it is stuck
dominant. So nothing may be connected to the receive pads.

**The letters `o` and `p` need two instances on one wire**: their four pads
joined by jumpers, the transmit pads open drain and the pads' pull-ups on the
wire, which is a bus with no transceiver at a rate the pull-ups can carry. The
letters look for the jumpers in the second receive pad and are skipped without
them; the jumpers may stay for the other letters. On the STM32F446RE the four
pads are PB8, PB9, PB12 and PB13 (`bus` in `test/st/nets_stm32f4.hpp`): two of
them are on the nets of the SPI, so the jumpers come out before another suite
runs.

**On a PC** the model of the block (`brio/host/sim_bxcan.hpp`) is a node that
puts real frames on a simulated wire bit by bit, stuffed and with their
checksums, arbitrates, acknowledges and destroys other nodes' frames. It is
written from the manual, from ISO 11898-1 where the manual leaves that to it,
and from the findings below where both are silent. The suite runs on it at six
core speeds, from a register access a cycle to one every two hundred, on a
pair that shares 28 banks and on a single instance with 14 on which the
time-triggered mode works, with an MSR.RX that follows the pin while the block
sleeps and with one that stands still, and the model lists each rule of the
manual the driver breaks on the way: one is a failure. Beside the letters the
program stages what no board can: the letters in the opposite order and twice
over, a node that sends its frame wrong, a disturbance at every bit of a
frame, a receiver that meets only errors. What this proves is the driver
against the description, not the silicon.

The suite's own strength was measured by breaking the driver on purpose: of 136
changes, each in a place a person gets wrong, the suite and those cases tell
135. The other changes nothing: it writes back the whole of TSR where the
driver writes RQCP's bits alone, and the bits it adds are read-only or already
as written.

```bash
(cd test && cmake --preset host && cmake --build --preset host --target test_st_bxcan)
build-cmake/host/test_st_bxcan
```

**On a board** the suite is the application `test_st_bxcan` of the family's
project, and its source names the pads and the bus clock. `brio flash` writes
it, and `brio run <board> z` runs every letter and counts the verdicts.

**What it leaves out**: the rate and the frame on a pad seen by another
instrument; a transceiver and a second chip; the freeze while a debugger halts
the core; what an operation costs the core.

## Bench findings

Measured on an STM32F446 at 180 MHz, its bus clock 45 MHz, with no transceiver
and no wire, the receive pads pulled up; an STM32F469 agreed on all but the
interrupts, the bus-off recovery by software and the rates of 3 and 1.5
Mbit/s, 50 and 10 kbit/s, which it did not run.

- **A node in loop-back needs eleven recessive bits on its receive pad** to
  leave initialization mode, though 32.5.2 has the pin's value disregarded:
  with the pad pulled down it never leaves, in loop-back alone or with silent
  mode added, and with the pad pulled up it does.
- After a master reset, the receive pad not claimed yet, MCR read 0x0001 0002
  and MSR 0x0000 0C0A: asleep, and WKUI, the wake-up flag, set.
- **A master reset keeps RQCP**: two mailboxes that had completed still said
  so after it, and the transmit line was entered as soon as its interrupt was
  enabled. 32.9.2 promises only MCR and the FIFOs' counts.
- **The time of a frame.** A standard frame of eight bytes, identifier 0x123 and
  byte k the exclusive or of 0x5A and k, is 109 bits with its one stuff bit. From
  the request to RQCP, in loop-back:

  | Rate | Time |
  |---|---|
  | 3 Mbit/s | 36.2 us |
  | 1.5 Mbit/s | 73.1 us |
  | 1 Mbit/s | 109 us |
  | 500 kbit/s | 218 us |
  | 250 kbit/s | 438 us |
  | 125 kbit/s | 878 us |
  | 50 kbit/s | 2198.5 us |
  | 10 kbit/s | 10998.4 us |

  That is the frame's 109 bits, to within the one it waits for a bit to begin.
  The two rates above 1 Mbit/s are the block's arithmetic: the standard has
  none such.
- **CAN2SB does not move with FINIT clear**: 20 written, 14 read back.
- **The second instance numbers its filters from zero**: a frame caught by
  bank 14, its first, carries index 0.
- **Requests made in initialization mode** go out once the node starts, by
  identifier or in the order asked for as `tx_fifo_priority` says.
- **Four frames in a FIFO of three** leave 1, 2 and 4 unlocked, 1, 2 and 3
  locked.
- **A frame that nothing answers fails at its first bit**: the node sends a
  dominant bit and reads its recessive pad, so LEC is 5, a dominant bit error,
  and not a missing acknowledge. Read as soon as the request was over, TEC was
  8 or 16; it goes on rising while the error flag is sent, whose dominant bits
  fail too. With `no_retransmit`, sixteen requests took the node off the bus,
  and TEC then read 248.
- **The way back from bus-off** at 1 Mbit/s took 1407 us, with `auto_bus_off`
  and after `request_bus_off_recovery()` alike: 128 times 11 bits are 1408.
  Both counters read zero after it, and without either the node stayed off.
- **Five frames sent and received are five entries** of the transmit line and
  five of FIFO 0's; one bus-off is one entry of the status line.

## Not covered yet

**Driver gaps:**

- **No active object** for the bus ([design/can.md](../design/can.md)).
- **The time stamp sent in a frame's last two bytes** (TGT, 32.7.2): the driver
  never asks for it.
- **The waits are counted in reads of a register**, not in bit times: at the
  lowest rates 200 000 reads can end before a frame does, and `init_mode()`
  then answers false though the mode is on its way.

**Implemented but not bench-verified:**

- **The driver in this form, on any chip**, and the suite: the model alone.
- **Everything that needs a second node**: arbitration, a real acknowledge, a
  node alone that stays error passive. The model has them (letters `o` and
  `p`), and a board does with four jumpers.
- **The wake-up by a dominant edge**, with `auto_wakeup` and without, and FIFO
  1's interrupt line.
- **The transmit pad**: nothing has been measured on it.
- **The time stamps**: no chip measured here has a working time-triggered mode.
- **The debug freeze**: its bit is written and read back.
- **The match index over banks that are not in use**: the manual's figure 343
  says that they count; no measurement was made with one below the bank that
  matched.
