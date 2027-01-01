# USART, version 4 of ST's block

This page is for a programmer who needs a serial port - a console, a line of
commands, a byte stream to another chip - or one of the other shapes the
block can take: RS-485, one shared wire, LIN, IrDA, a smartcard, a
synchronous master. The block is version 4 of ST's USART: eight-character
FIFOs each way, a clock prescaler, a kernel clock of its own. The STM32G0,
the STM32G4 and the STM32H5 carry it, and one driver, `brio/st/usart_v4.hpp`,
serves all three ([README.md](README.md) says what a version is and how its
description is proven). The low-power UART that sits beside it is on [a page
of its own](lpuart_v4.md); its transport is the one of this page. Section
numbers 33.n are RM0444's, the STM32G0's manual ("Documents of record" maps
them to the other two).

What a chip decides around the block - which instances it has and what each
can do, their addresses, clock gates, kernel clocks, interrupt lines, DMA
requests and pads - is on the family's page: [the
STM32G0's](../stm32g0/usart.md), [the STM32G4's](../stm32g4/usart.md) and [the
STM32H5's](../stm32h5/usart.md).

A program includes its family's `usart.hpp` and writes the names that header
gives: `Usart<n>` is the instance, one function per register fact;
`Uart<n, pins, ...>` the byte transport, with a ring each way served from the
interrupt; `Rs485`, the same transport driving a transceiver; `SyncHost`,
`IrdaLink`, `AutoBaud` and `Smartcard` four protocol shapes used a few
characters at a time. They are aliases of this driver's `UsartV4`,
`UsartV4Uart`, `UsartV4SyncHost` and so on over the family's table of facts,
and a program names neither the templates nor the table.

The smallest use, the console on the STM32G0's Nucleo boards (an excerpt: the
family's page writes out the clock it assumes and the vector's name on each
part):

```cpp
constexpr brio::UartPins console_pins{
    .tx = {'A', 2, brio::PinFunction::af1},   // USART2_TX, DS13560 table 13
    .rx = {'A', 3, brio::PinFunction::af1},   // USART2_RX
};
using Serial = brio::Uart<2, console_pins>;
constexpr Serial serial;

extern "C" void USART2_LPUART2_IRQHandler() { (void)Serial::isr(); }

if (!Serial::init(clock, 115200)) { for (;;) {} }  // after SysClock::init(); false: the rate is out of reach
brio::print(serial, "hello", brio::crlf);
```

`console_pins` names the two pads with the alternate function the data sheet
gives them, which nothing in the code can check; `Serial` is instance 2 with
every other argument at its default - the ring sizes, no DMA engines, the
default options, the handler bodies in flash; `serial` is an empty object, the
argument `print` takes; the handler, under the part's name for the vector,
calls the transport's interrupt body; `init()` takes the clock's object and
the baud rate.

What decides correctness even there: `init()` after the clock's, since the
divisor is computed from the rate the clock type claims for the kernel clock
and is not read from the hardware; the vector bound to `isr()` by the program,
since nothing else serves the rings; and the rings' one producer and one
consumer, so `write_byte`, `write_bulk` and `print` belong to `main` or an
active object's handler (a component with its own event queue, served one event
at a time by the kernel), never to an interrupt handler. `print` waits until
the transmit ring has taken every byte
([design/serial.md](../design/serial.md)).

## Documents of record

| Document | Revision | Chapters used |
|----------|----------|---------------|
| RM0444, STM32G0x1 reference manual | Rev 6 | ch. 33 (33.4 tables 183/184 the implementation, 33.5 the functional description, 33.8 the registers) |
| RM0440, STM32G4 reference manual | Rev 9 | ch. 40 (40.4 table 370, 40.5, 40.8) |
| RM0481, STM32H52x/53x/56x/57x reference manual | Rev 6 | ch. 56 (56.4 tables 624/625, 56.5, 56.8) |
| ES0548, STM32G0B1 errata | Rev 3 | 2.11.1 (a glitch in the stop bit), 2.11.2 (the prescaler split's documentation), 2.2.4 (no wake on a divided HSI16) |
| ES0418, STM32G071 errata | Rev 5 | 2.12.4 (clearing ABREN during a reception) |
| ES0430, STM32G47x/G48x errata | Rev 10, silicon revision X | 2.16.1 to 2.16.4 |
| ES0565, STM32H562/563/573 errata | Rev 9, silicon revision X | 2.16.1 to 2.16.5 |

33.n is 40.n in RM0440. RM0481 has one subsection more in the functional
description, "USART clocks" (56.5.3), and one register page more, the
FIFO-off view of CR3 (56.8.5): so 33.5.n is 56.5.(n+1) from 33.5.3 on, and
33.8.n is 56.8.(n+1) from 33.8.5 on.

**What the three manuals say differently**, and what the driver does with it:

- **The implementation table.** All three name the same classes, full and
  basic, and give them different rows. On the STM32G0 a basic USART has no
  FIFO, no prescaler, no kernel clock of its own, no wake from Stop, no
  smartcard, IrDA, LIN, receiver time-out, Modbus or auto-baud, and has
  synchronous mode (table 184). On the STM32G4 and the STM32H5 a basic UART
  has all of those and lacks synchronous mode and smartcard (tables 370 and
  625). So a chip's table states every row per instance (`UsartV4Features`),
  and a verb refuses on the row it needs, never on the class.
- **Three locks.** RM0481 alone says the two FIFO thresholds are written with
  UE clear; RM0444 lets the node address be written with only the receiver
  off, RM0481 only with UE clear. The driver takes the stricter reading.
- **The DMA enables.** RM0481 adds "The DMAT bit must not be cleared before
  the DMA end of transfer", and the same of DMAR. The transmit engine never
  clears DMAT before a release; the receive engine's kick ("The engine slots"
  below) drops DMAR under a running ring, so whether it is used is the
  chip's: it is on the STM32G0 and the STM32G4 and off on the STM32H5.
- **The errata.** All three families have the glitch in the stop bit (ES0548
  2.11.1, ES0430 2.16.2, ES0565 2.16.1) and the corruption when ABREN is
  cleared under a reception (ES0418 2.12.4, ES0430 2.16.3, ES0565 2.16.4),
  which `auto_baud_off()` answers by refusing with UE set. On the STM32G4 and
  the STM32H5 NE is set by noise on the start bit with ONEBIT set (2.16.4,
  2.16.5); on the STM32G4 TC rises early in synchronous slave mode (2.16.1: no
  slave task here); on the STM32H5 DMAT cleared and set again stops the
  requests (2.16.2: the driver sets it once a bring-up), and on its revision A
  half a stop bit fails in smartcard reception (2.16.3).

## What a chip's table states

The concept `UsartV4Chip` in `brio/st/usart_v4.hpp` lists what the driver asks
of a chip, each member with its reason, on top of what every ST driver asks
(`StChip`, `brio/st/chip.hpp`). A family writes two such tables, one of its
USARTs and one of its LPUARTs. In short:

- each instance: whether the part has it, its registers, its interrupt line,
  its rows of the implementation table, its clock gate and reset, its kernel
  clock's selector, its two DMA requests;
- each kernel clock: whether it follows the core's rate or has one of its own,
  what that rate is, whether it runs in Stop, whether its source runs now;
- two facts of the chip: `copy_crossover`, the length from which `write_bulk()`
  copies with `memcpy` and not byte by byte, and `rx_request_restart`, whether
  the receive engine's kick is used.

A fixed rate of 0 says the rate is not one constant: the program's clock type
decides it (the STM32H5's HSI, after its divider). The transport then asks the
clock type, and the forms of its verbs that take a rate alone do not compile.
`init()` answers false, and touches nothing, for a kernel clock whose source
is off where the chip's table can tell; the STM32G0's answers true for every
source, unmeasured.

## What the silicon does

**Configuration is written with UE clear.** BRR, CR1's frame fields,
CR2, CR3, GTPR and PRESC are all "can only be written when the USART is
disabled". Every resource verb that touches such a field returns false
and stores nothing while UE stands rather than trusting the silicon to
ignore it - on the STM32G0's LPTIM a forbidden write lands anyway
([../stm32g0/lptim.md](../stm32g0/lptim.md)), so the refusal is the
driver's. RM0481 adds the clause to CR3's two FIFO threshold fields,
which the driver already writes with UE clear.

**The baud generator has two encodings and OVER8's is not a divisor**
(33.5.7). With OVER8 = 0, BRR = USARTDIV = usart_ker_ck_pres / baud.
With OVER8 = 1, USARTDIV = 2 x that and then BRR[15:4] = USARTDIV[15:4],
BRR[2:0] = USARTDIV[3:0] >> 1, BRR[3] = 0 - the low bit of the fraction
is DROPPED and bit 3 must be clear. USARTDIV >= 16 either way, which
puts the ceiling at kernel/16 and kernel/8. **OVER8 buys range and no
resolution**: with USARTDIV's last bit dropped, the rate is
2 x kernel / (an EVEN USARTDIV) - kernel / n for a whole n, as at
OVER16 - so the two encodings make the same lattice of rates, OVER8
alone reaching n = 8..15 (33.5.7's first example writes 1667 and the
generator divides by 1666). The divisor is the nearest even number to the
quotient: 460800 baud from 16 MHz asks for 69.44 and gets 70, 457142 baud. A rate between two rungs of kernel / n is
not reachable by choosing the oversampling: at a 64 MHz kernel clock,
7.5 Mbaud is n = 8.53, 5 % from either neighbour. And what the divisor divides
is `usart_ker_ck_pres`: the KERNEL clock the CCIPR multiplexer chose,
AFTER the PRESC prescaler - never PCLK by assumption. Which clocks the
multiplexer offers, and which of them follow the program's clock, is
the family's (its table's `KernelClock`, `follows_core` and
`fixed_kernel_hz`).

**TXE is a condition and ORE is a storm.** TXE reads 1 whenever the data
register is empty, so its interrupt is armed only while the ring holds
something and disarmed from the handler when it runs dry. ORE raises the
interrupt whenever RXNEIE is set (33.8.9) and is cleared only through
ICR.ORECF: a handler that reads RDR and leaves ORE standing re-enters
for ever. **WUF is the same shape one flag along**: with UESM and WUFIE
set, a WUF nobody clears makes the vector re-enter until the watchdog
reboots the board (measured on the STM32G0: IPSR 44 with ISR bit 20
standing). Every error flag
has its ICR twin and every handler here clears what it can see.

**RDR holds the last GOOD byte when ORE is set**; FE/NE/PE belong to the
byte in RDR, so a framed or parity-failed byte is dropped precisely and
a noisy one is kept and counted. **In FIFO mode 33.5.4 stores those
three flags WITH EACH ENTRY**, so a draining handler must read ISR
BEFORE every RDR or the attribution slides by one and a good byte
inherits its neighbour's framing error. **And the flags are cleared
BEFORE the RDR read that pops their entry**: a flag the next entry
carries too is the same ISR bit, still standing, and a clear after the
pop takes the next entry's with it - measured on the STM32G0 from a
foreign sender, six frames of the wrong parity drained from the RXFIFO
read three PE with the clear after the read and six with it before;
the task clears first.

**The FIFOs are the transport's default, where the instance has them.**
An instance whose row has the FIFO (on the STM32G0 a full USART and
every LPUART; on the STM32H5 every instance) carries an 8-deep transmit
FIFO and an 8-deep receive FIFO behind CR1.FIFOEN (33.5.4), and three
conditions pace the transmit side instead of one: TXFNF (not full), TXFE
(empty) and TXFT, the threshold TXFTCFG names - code 101 being "TXFIFO
becomes empty" (33.8.4), which rises as the shift register takes the
last entry, so a handler refilling all eight places has a whole frame
before the wire would idle. All three are conditions, like TXE, so the
interrupt is still armed only while the ring holds something. TC changes
meaning with them: it waits for the TXFIFO AND the shift register
(33.5.5, step 8), up to nine frames after the last byte left the ring
where the one-register transmitter left two. Two exclusions come with
the bit: 33.8.1's note forbids it in LIN and IrDA mode, and 33.5.21 makes
a wake from Stop on an ADDRESS MATCH need mute mode once the FIFO is on.

**The receiver has a level, a time-out and an idle line, and no flag
needs RDR to clear it.** RXFT rises when the RXFIFO holds the RXFTCFG
level (33.8.10); RTOF when the line has been silent for RTOR.RTO bit
times past the last stop bit (33.5.16, where the instance's row has
it), within two
samples of it; IDLE after a whole idle frame, once a burst - 33.8.10's
note keeps it from rising again until a character has. Every one of
them, and FE, NE, PE and ORE, is cleared by its ICR bit (33.8.11): on
this block no clear is a read sequence, so a receive channel is never
robbed of a byte by an error being cleared. Under DMAR, EIE raises the
vector on FE, NE and ORE and PEIE on PE, and with CR3.DDRE clear the
character an error belongs to is NOT transferred and the next good one
is (33.8.4).

**TE sends an idle frame first** (33.5.5), which is why the pads are
handed to the peripheral BEFORE UE/TE are raised - and why the RX pad
gets a pull-up, so an unconnected line reads idle instead of noise.

**Single-wire half duplex is this IP's loop-back.** There is no
LBME here; CR3.HDSEL connects TX and RX internally, drops the RX pin and
RELEASES the TX pin whenever nothing is transmitted, so the pad is
alternate-function OPEN DRAIN with a pull-up - 33.5.15 asks for an
external one and on the STM32G0 the internal 40 k serves - and the
instance hears every byte it sends. Where the line has
no other driver - the loop of a port that hears itself, or a link whose
far end only listens - the option `single_wire_push_pull` drives the pad
push-pull while a frame goes out, the pull-up holding it between frames:
the open drain rises on the pull-up alone, an RC a link wire's load
slows further ([../stm32g0/usart.md](../stm32g0/usart.md), "The baud
generator").

**One pad, two or three jobs.** On the STM32G0 `USARTn_RTS_DE_CK` is the
flow-control RTS, the RS-485 driver enable AND the synchronous clock
(DS13560's tables; ch. 33 never says so); RM0481's own pin table (56.5.2)
shares DE with RTS and keeps CK apart. RTS and DE are one driver either
way: an instance does one of them, never both - which is a compile-time
refusal in the task.

**The driver enable holds the bus for the whole message, and TC waits for
it** (33.5.20). DE rises DEAT sample times before the start bit and falls DEDT
sample times after the last stop bit, a sample being 1/16 of a bit, or 1/8 under
OVER8. TC rises as DE falls and not at the end of the stop bit, which the manual
does not say ("Bench findings"): a program that waits for TC, or for
`tx_idle()`, before it stops the port or changes its rate does not cut the
deassertion time. A word written during that time keeps DE up and TC down, and
its start bit comes when DEDT and DEAT are both over (33.8.1).

## Types and verbs

- `Usart<n>` (`UsartV4<Chip, n>`) - the instance. `regs()`,
  `irq()`, `bus_clock(on)`, `features` (its row of the implementation table, a `UsartV4Features`),
  the capability constants read off it (`is_full`, `has_prescaler`,
  `has_fifo_mode`, `has_synchronous_mode`, `has_lin_mode`,
  `has_receiver_timeout`, `has_smartcard_mode`, `has_irda_mode`,
  `has_auto_baud_mode`, `fifo_depth`, `exti_line`, `has_clock_select`).
- The configuration verbs, every one enable-protected:
  `kernel_clock(UsartClock)`, `configure(UartFormat, brr)`,
  `stop_bits(UartStop)` (the 0.5/1.5 codes `UartFormat` cannot name),
  `oversampling(over8)`, `prescaler(UsartPrescaler)` (the twelve codes;
  a Reserved one is REFUSED, because 33.8.14's note says the silicon
  turns it into divide-by-256), `fifo(bool)` (turning it on REFUSED in
  LIN or IrDA mode, and `lin()` / `irda()` refusing with it on - 33.8.1),
  `fifo_thresholds(rx, tx)`, `swap`, `invert(tx, rx, data)`,
  `msb_first`, `half_duplex`, `one_bit_sampling`, `overrun_disable`,
  `flow_control(rts, cts)`, `driver_enable(DriverEnableConfig)`,
  `mute_mode(MuteConfig)`, `character_match(ch)`,
  `receiver_timeout_enable` + `receiver_timeout(bits)` (two verbs: the
  value is taken at any time, as 33.8.7 lets RTOR move on the fly, and the
  enable is refused under UE by the driver's own choice, 33.8.3 asking
  nothing of RTOEN), `block_length(blen)`,
  `lin(LinConfig)`, `synchronous(SyncConfig)`,
  `smartcard(SmartcardConfig)`, `irda(IrdaConfig)`,
  `auto_baud(AutoBaudMode)`, `wake_from_stop(UsartWakeSource)` +
  `wake_line(on)`, `guard_time(gt)`, and an `*_off()` for each mode.
  Each of the five modes REFUSES the company its own section forbids
  rather than writing a combination the silicon does not define.
- Live verbs: `enable`, `request(UsartRequest)` (RQR's five write-only
  strobes), `send_break()`, `auto_baud_restart()`, `status()`,
  `flag(mask)`, `clear_flags(icr_mask)`, `read_data`/`read_word`,
  `write_data`/`write_word`, `stop_retries()` (33.8.4's one documented
  escape from the enable rule), the interrupt enables under the guard,
  `dma_transmit`/`dma_receive` (legal with UE set: 33.8.4 gives DMAT and
  DMAR no "only when UE = 0" clause), `rx_request_restart()` (DMAR
  dropped and raised again, the receive engine's kick below),
  `dma_rx_request()`/`dma_tx_request()` (the family's request numbers,
  published by the peripheral that owns them), `reset()`. Each verb
  for a mode refuses where the instance's row has not got it.
- `Lpuart<n>` - the same surface over the low-power UART: [its page](lpuart_v4.md).
- `UsartFlag` / `UsartClear` / `UsartInterrupt` - every ISR bit by BOTH
  names the register description gives it (`rxne` and `rxfne`, `txe` and
  `txfnf`), every ICR twin, every CR1 enable.
- The options - the constexpr struct that is the task's options template
  argument, after the two engine slots - `UartOptions`: `kernel_clock`,
  `prescaler`, `over8`, `fifo` +
  `rx_threshold`/`tx_threshold`, `swap`, `invert_tx`/`invert_rx`/
  `invert_data`, `msb_first`, `half_duplex`, `tx_speed` (the TX pad's
  slew class, low by default), `single_wire_push_pull` (the half-duplex
  pad driven while a frame goes out, refused at compile time without
  `half_duplex`), `one_bit`,
  `overrun_disable`, `driver_enable` + `de_pin`/`de_assertion`/
  `de_deassertion`/`de_active_low`, `rts`/`cts` + their pads,
  `wake_from_stop`, and `rx_priority` - the receive engine's level in
  the family's DMA arbitration, the family's highest by default and
  refused on a port with no receive engine (docs/design/dma.md). A
  family adds the makers (the STM32G0's `uart_half_duplex()`,
  `uart_with_driver_enable()`). `fifo` is a `UartFifo`, THREE states a
  bool converts to: stated on (`.fifo = true`, refused at compile time
  on an instance with no FIFO), stated off (`.fifo = false`), and
  unstated - the default - in which the task decides. `tx_threshold`
  defaults to `full_or_empty` (the transmitter refills an EMPTY FIFO),
  and `none` makes it ride TXFNF; `rx_threshold` defaults to `half` -
  the receiver paced by RXFT, its tail by the receiver time-out where
  the instance has one and by IDLE where it has not (an LPUART) - and
  `none` keeps RXFNE, a character an entry; under a receive engine the
  receive threshold is the task's (seven eighths, the FIFO wedge's watch)
  and a stated `rx_threshold` is refused; `rx_timeout` is RTOR.RTO in
  bit times, 10 by default.
- `Uart<n, pins, rx_size = 64, tx_size = 256, TxEngine, RxEngine, opts,
  Placement = InFlash>` (`UsartV4Uart` over `Usart<n>`; `LpUart` over
  `Lpuart<n>`) - `Placement` is where the two interrupt
  bodies run from (util/placement.hpp; the STM32G0's measurement is
  [../stm32g0/usart.md](../stm32g0/usart.md), "Where the hot paths run
  from"), and `init(clock, baud, format)`,
  `isr()`, `dma_isr()`, `harvest()`, `write_byte`/`write_bulk`,
  `read_byte`/`read_bulk`, `read_span`/`consume` (the receive run in
  place; with a receive engine `consume()` answers whether the run was
  intact), `rx_skips` (the count of gaps in the stream the receive ring
  hands out, never cleared: the epoch util/line_reader.hpp watches;
  what counts as a gap is the next item),
  `rx_pending`, `tx_idle` (the wire's: nothing queued, no block in
  flight, TC set), `serves`/`prepare(hz)`/`commit(hz)` (busy while a
  byte is on its way out or a character received waits in the receiver,
  BRR written with UE down at the commit),
  `set_baud(hz, baud)` (never waiting: `busy`, on the same two
  conditions, `unreachable`, `closed` or `done`, nothing written but on
  `done`; "A change of rate" below), `tx_tail_frames` (two
  without the FIFO, its depth plus one with it), `actual_baud(hz)`, `can_baud(hz, baud)` and
  their clock-tag forms `set_baud(clock, baud)`, `actual_baud(clock)`,
  `can_baud(clock, baud)` (the only ones that compile for a kernel
  clock whose rate the clock type decides), `min_hz_for`,
  `kernel_hz<Clock>()`, the counters (`rx_overruns`, `hw_overruns`,
  `frame_errors`, `parity_errors`, `noise_errors`, `dma_faults`,
  `wakes`, `rx_kicks` - eight bits each, SATURATING at 255: a storm of
  errors never reads back as a few), `rx_parks` (the receive engine's watch taken down, since
  `init()`), `clear_errors`, `release()`, and `fifo_mode` - the FIFO
  decision as the instantiation resolved it: the option where it is
  stated, otherwise ON where the instance has the FIFO
  (`has_fifo_mode`) unless `wake_from_stop`
  is an address match, and `rx_paced` and `rx_tail` - the receiver's
  pace and the flag that ends a burst, as the instantiation resolved
  them. The public surface is
  IDENTICAL to avrxt's and samc21's, which is what lets
  `util/line_reader.hpp` and `print()` compile here untouched.
- `rx_skips()` counts a gap in two ways. Without a receive engine, one
  at the consumer's next look after `isr()` reported a byte lost -
  refused by a full ring, dropped for FE or PE, or overrun - the look
  discarding what the ring held, so where in the drain the loss fell
  does not matter. With an engine, the ring's own skips plus each ORE,
  FE or PE the channel never took and each restart after a transfer
  error.
- `tx_room()` is the bytes `write_bulk()` would take now, the transmit
  ring's free count (util/stream.hpp's `RoomSink`,
  [design/serial.md](../design/serial.md)): it grows as the handler moves
  the ring into TDR, a byte an entry or with the FIFO on as much as TXFNF
  lets through, and a block at a time under a transmit engine, whose
  block holds its run in the ring until its completion. `tx_drained()` is
  the transmit edge (`EdgeSink`), true once each time the ring ran dry:
  raised by `isr()` on the transmit entry that finds the ring empty and
  disarms, or by `dma_isr()` on the transmit completion that leaves the
  ring empty, and read by the program's glue right after that body, in
  the same vector (the instance's, or the transmit channel's). Both are
  the LPUART's task's too.
- `Rs485<...>` - the same task with the driver enable filled
  in. **`OneWire` is NOT a task here**: 33.5.15 is a bit, so single-wire
  is the task with `half_duplex` in its options, where the AVR stratum
  spells a task.
- `SyncHost<n, pins, ck>`, `IrdaLink<n, pins>`, `AutoBaud<n>` and
  `Smartcard<n, pad, ck>` - polled tasks over the resource, with no ring
  and no interrupt of their own: they are protocol shapes used a few
  characters at a time, not byte transports. A ring-fed version of any
  of them is a `Uart` with that shape's own `configure()` call.
- `usart_brr(hz, baud)` / `usart_brr_over8(hz, baud)` (two verbs
  and not one with a bool: "What it costs" has the reason), `usart_actual_baud` /
  `usart_actual_baud_over8`, `usart_min_hz` / `usart_min_hz_over8`,
  `usart_kernel_hz(ker, presc)`, and the LPUART's `lpuart_brr`,
  `lpuart_actual_baud`, `lpuart_min_hz`, `lpuart_max_hz` - constexpr,
  and the suite checks the chapter's own examples.

## How to use it

The pads, vectors and part names below are the STM32G0's; on another family
the pads and the vector change and the rest stands. The console:

```cpp
constexpr brio::UartPins console_pins{
    .tx = {'A', 2, brio::PinFunction::af1},   // USART2_TX, DS13560 table 13
    .rx = {'A', 3, brio::PinFunction::af1},   // USART2_RX
};
using Serial = brio::Uart<2, console_pins>;
constexpr Serial serial;

extern "C" void USART2_LPUART2_IRQHandler() {     // the SHARED line's name
    if (Serial::isr()) { brio::post<SerialLines>(brio::RxActivity{}); }
}

if (!Serial::init(clock, 115200)) { for (;;) {} }  // after SysClock::init(); false: the rate is out of reach
brio::print(serial, "hello", brio::crlf);
```

USART2 is a FULL instance on the G071 and G0B1 classes, so this console
runs in FIFO mode: a print costs one interrupt per eight characters.
On the G031 class USART2 is BASIC and the same line builds the
one-register transport (`Serial::fifo_mode` says which). The same
console with its interrupt body in SRAM, the vector left where it is -
436 bytes of SRAM, a fourteenth off every entry:

```cpp
using Serial = brio::Uart<2, console_pins, 64, 256, brio::NoDmaEngine, brio::NoDmaEngine,
                          brio::UartOptions{}, brio::InRam>;
```

A one-wire link on a single pad, a port that keeps its rate through a
clock change, and one that keeps the FIFO OFF - one character per
interrupt, the shape a program asks for by name:

```cpp
constexpr brio::UartOptions one_wire = brio::uart_half_duplex();
using Bus = brio::Uart<1, u1_pins, 64, 64, brio::NoDmaEngine,
                       brio::NoDmaEngine, one_wire>;

constexpr brio::UartOptions on_hsi{.kernel_clock = brio::UsartClock::hsi16};
using Steady = brio::Uart<1, u1_pins, 128, 512, brio::NoDmaEngine,
                          brio::NoDmaEngine, on_hsi>;

constexpr brio::UartOptions one_register{.fifo = false};
using Plain = brio::Uart<1, u1_pins, 64, 256, brio::NoDmaEngine,
                         brio::NoDmaEngine, one_register>;
```

RS-485, whose DE rides the RTS pad and whose timings are SAMPLE times -
1/16 of a bit at OVER8 = 0 and 1/8 at OVER8 = 1, which is the one thing
about the feature that is easy to get wrong:

```cpp
constexpr brio::PinSel de{'B', 3, brio::PinFunction::af4};  // USART1_RTS_DE_CK
using Link = brio::Rs485<1, u1_pins, de, /*DEAT*/ 16, /*DEDT*/ 16>;
```

RTS (`rts` and its pad) speaks for the receiver and not for the receive ring:
it rises when RDR, or the FIFO, is full (33.5.20), which covers a handler or a
channel that comes late. The handler empties the receiver whatever the ring
holds, and a circular channel writes on, so a consumer that stops reading loses
characters while RTS invites more, and `rx_overruns()` counts them: the ring's
size, or the protocol, has to cover the consumer.

A port that wakes the core out of Stop. The kernel clock must be one
that survives Stop and the task refuses PCLK and SYSCLK at compile time;
the obligations it CANNOT enforce are 33.5.21's and the caller's - no
transfer ongoing at entry, REACK checked after the enable, DMA reception
disabled first:

```cpp
constexpr brio::UartOptions waker{
    .kernel_clock = brio::UsartClock::hsi16,
    .wake_from_stop = brio::UsartWakeSource::start_bit,
};
```

## The receive side

What chapter 33 offers a byte transport's RECEIVER, item by item:

| item (RM0444) | used? |
|---|---|
| RXNE / RXFNE, a character waiting (33.8.10) | the one-register receiver's pace (a BASIC instance), and the FIFO's under `rx_threshold = none`; the request a receive channel answers |
| the RXFIFO, eight deep, its flags per entry (33.5.4) | on wherever the instance has it; the drain reads ISR before every RDR, so each entry's FE/NE/PE are its own |
| RXFT at RXFTCFG's level (33.8.4) | under a receive engine, THE WEDGE'S WATCH at code 100, seven eighths: the FIFO one entry and the shift register short of an overrun, where the kick still loses nothing ([../stm32g0/usart.md](../stm32g0/usart.md), "The receive FIFO under a starved channel"); without one, THE PACE of the FIFO receiver, at code 010 - half the FIFO: one entry drains four characters or more, and a handler five frames late loses nothing (four places and the shift register); three quarters would save a twelfth of an entry a character and leave three frames of slack, which the top rate (a frame is 320 cycles at 2 Mbaud) does not afford beside the image's longest handler |
| the receiver time-out, RTOF after RTOR.RTO bit times (33.5.16) | the TAIL of the paced receiver on a FULL instance, at ten bit times: the characters below the level are delivered within two frames of the last stop bit, and a burst costs one entry more |
| IDLE, one idle frame once a burst (33.8.10) | the tail where the instance has no time-out (an LPUART), and THE EDGE OF A RECEIVE ENGINE on every instance - a channel can sit on a BASIC USART or an LPUART, and IDLE is the flag table 184 gives them all |
| EIE, PEIE under DMAR (33.8.1, 33.8.4) | armed with a receive engine: every error enters the vector once and is counted there, exactly |
| DDRE (33.8.4) | left clear: a character with an error is not transferred, the next good one is, the channel keeps running |
| the ICR clears (33.8.11) | every flag, errors included: no clear reads RDR, so none takes a byte from under a channel |
| the character match, CMF (33.5.11) | declined: an end-of-line edge would serve a line protocol and nothing else; the time-out serves every stream, and the console's lines are the line assembler's |
| OVRDIS (33.8.4) | declined as a default: it bypasses the RXFIFO (measured) and silences the overrun it would hide |
| a channel's half and full marks, circular (RM0444 10.4.6) | the engine's edge on a stream with no silence ([dma.md](../stm32g0/dma.md)) |
| the single-wire loop, HDSEL (33.5.15) | under `half_duplex`: the receiver hears every frame its transmitter sends |

**THE EDGE COMES FROM A VECTOR.** Without an engine `isr()` reports the
ring's empty -> non-empty transition across one entry - a level or the
tail. With one, the line's IDLE enters `isr()` and the ring's half and
full marks enter `dma_isr()`, and both run `harvest()`: the receive
errors read and cleared through ICR, a channel a transfer error stopped
started again, and the EDGE - true when the ring holds bytes and the
consumer has looked and found it empty since the last true, the look
being the ring's `waiting()`, which writes nothing and so is a vector's
to ask while the consumer holds a run. The consumer sets its "looked"
flag before it looks and clears it when the look found bytes, so a byte
landing between the two is reported twice at worst and never not at
all. `harvest()` stays public and idempotent; nothing needs to poll it.

**THE COST**, counted in the release listing and measured with
`bench_stm32` letter `u` on the Nucleo-G0B1RE at 64 MHz (USART1's single
wire, the transmitter on its engine so USART1's vector serves the
receiver alone; `isr` includes the meter's 118 cycles an entry):

| receive of 256 bytes | entries | cycles an entry | cycles a byte |
|---|---|---|---|
| RXFNE, a character an entry (`rx_threshold = none`) | 256 | 212 | 212 |
| RXFT at half + the time-out (the default), 115200 and 1 Mbaud | 64 | 385 | 96 |
| the same at 2 Mbaud | 52 | 442 | 90 |
| the receive engine (the DMA vector, a block of the transmitter's included) | 3 | 275 | 3.2 |

The 1 and 2 Mbaud rows, and the edge's latency at 1 Mbaud below, are the
loop's with PA9 unloaded: with a link wire on the pad the open-drain loop
carries nothing above 460800.

The paced drain is 23 instructions a character with no call in a
console's vector - the ISR load and its test, the RDR load and the
ring's push inline; the error flags are tested on the ISR word in hand
and served off the character's path, a loss reported to the ring there -
and an entry adds the prologue, the tail's ICR store and the edge's two
ring loads. The bench's USART1 vector serves four transports in one
function, and there gcc reloads the ring's address from the literal pool
at every character: 25 instructions, the table's 96 cycles a byte; the
same receiver's body in a function of its own reads 94, beside 95 for a
plain Ring's (one session, the call inside the meter). The engine's edge costs one entry
of `isr()` (an ISR load, the IDLE clear) and a call of `harvest()`.

**THE EDGE'S LATENCY**, from the burst's last stop bit (TC rising) to
the vector's true, on a burst of 17 - one past four levels: the paced
receiver 1.06 frames at 115200 (the time-out's ten bits, its two
samples and the entry), and at 1 Mbaud the tail taken by the level's
own entry before the stop bit has ended; the engine's IDLE 1.06 frames
at 115200 and 1.40 at 1 Mbaud.

**`tx_idle()` is the wire's**: the ring empty, no transmit block in
flight, and TC - which the handler's TDR stores clear and a transmit
block clears through ICR when it starts (33.5.19's step 6), so a TC
left by the previous block never answers for this one. With `driver_enable`
TC waits for the deassertion time, so a port that is idle has let the bus go.

**THE COPY INTO THE RING.** `write_bulk()` copies a run of 24 bytes or
more with the runtime's `memcpy` whatever the alignment of its two ends,
which copies words across alignments too
([design/runtime.md](../design/runtime.md)), and a shorter one with its
byte loop. Measured with letter `u` on the STM32G0B1RE at 64 MHz, two
wait states: the loop is 4 cycles and 9 a byte, 184 for 20 bytes and
220 for 24; `memcpy` 125 and 132 with the two ends aligned alike, 228
and 238 with the destination a byte past a word. The ring's head is at
any offset of its word, so the ends are aligned alike one time in four,
and taken so `memcpy` is ahead from 24 bytes.

**AGAINST THE VENDOR**, ST's HAL v1.4.7 on the same board and loop in a
scratch program (brio's crt, clock and console around it): its FIFO
receive (`HAL_UART_Receive_IT` with `HAL_UARTEx_EnableFifoMode` at half,
`UART_RxISR_8BIT_FIFOEN`) is 107 cycles a byte on 256 bytes against
brio's 96 - and it needs the length up front: its tail is taken one
character an entry once fewer than a level remain. Its character-at-a-
time receive is 184 cycles a byte and LOSES BYTES at 2 Mbaud (130 of
256 wrong), where this transport's lost none at any rate.
`HAL_UARTEx_ReceiveToIdle_DMA` - IDLE, the channel's half and full,
EIE and PEIE, the shape adopted here - tells its burst 1.04 frames after
the last stop bit at 115200 and 1.34 at 1 Mbaud (its transmit-complete
callback the reference), brio's engine 1.06 and 1.40: the same edge,
within the instrument's own reach.

### A change of rate

BRR is written with UE down, and UE down empties the receiver: "all the
USART_ISR status flags are reset" (33.8.1). In FIFO mode the handler takes a
burst's last characters at the receiver time-out, ten bits after the last one,
so for that long a character received is in the FIFO and not in the ring.
`set_baud()` and a dynamic clock's `prepare()` therefore answer `busy` while
RXNE stands, as they do while a byte is on its way out. The time-out ends it
by itself: a program asks again, as it does for the transmitter.

```cpp
// The far end has said "ok" and changes its rate; so does this one.
// A time event asks again while the answer is busy.
if (Link::set_baud(clock, 1'000'000) == brio::BaudChange::busy) {
    retry.arm(1);
}
```

33.8.1 asks for the DMA channel to be disabled before UE falls, because UE
takes the DMA requests back with the flags. `set_baud()` and `commit()` leave a
receive engine's channel armed instead: a channel stopped can only begin its
ring anew (10.4.5 has no suspend and resume), which would lose the characters
unread in it. With RXNE down no request stands for UE to take back, and that is
what the answer `busy` has made sure of; `commit()` has it from `prepare()`.

Two verbs do not ask. `commit()` follows a `prepare()` that answered `ready`,
and loses a character only if one came between the two. `fail_over()`, called
after a crystal's failure, loses what the receiver held, up to nine
characters, and no count tells of them.

## The engine slots

The task's two optional slots take a family's DMA engines; with the
family's empty slot (`present = false`, the default) every engine branch
compiles to nothing. What a present engine must offer is
`UsartV4TxEngine` and `UsartV4RxEngine`, checked where a task names it:

- a transmit engine: `arm(data, request, level)` once at `init()`;
  `claim()` / `unclaim()` (the claim alone is taken under the guard),
  `launch(run)` over the transmit ring's contiguous run, `busy()`,
  `service()` returning its flags with `flag_complete` and `flag_error`,
  `complete()` returning the run's length, `abandon()` and `stop()`;
- a receive engine: `arm(data, request, storage, level)` over the whole
  receive ring's storage, circular, its count the ring's producer index
  (`util/ring.hpp`'s HardwareRing); `start()`, `idle()` (a ring never
  stops on its own, so an idle channel was stopped by a transfer error),
  `service()` with the same two flags, `complete()`, `abandon()`,
  `stop()`.

The three families fill them, each with the `DmaTxEngine` and the
`DmaRxEngine` of its `dma.hpp`.
What the task's comments say of the FIFO wedge, its kick and the watch
was measured on the STM32G0 (below, and
[../stm32g0/usart.md](../stm32g0/usart.md), "The receive FIFO under a
starved channel") and cites RM0444's DMA chapter; the kick is the
chip's `rx_request_restart`, and the STM32H5 runs without it, its
ring measured at 10 Mbaud under thirteen copies, and starved only when
ranked below them ([../stm32h5/dma.md](../stm32h5/dma.md)).

### What the transport does with them

Written on the STM32G0, whose measurements these are
([../stm32g0/dma.md](../stm32g0/dma.md)); what differs elsewhere is said where
it does. `Uart<n, pins, rx_size, tx_size, TxEngine, RxEngine, opts>` takes a
`DmaTxEngine` and/or a `DmaRxEngine`; both default to
`NoDmaEngine`, which is a TAG and not a base class - `present` is all the
task asks about and it asks with `if constexpr`. Each family has it in a header of its
own, `dma_engine.hpp`, so that a program with a console does not carry the
DMA driver.

- **CR3.DMAT / CR3.DMAR** are set in `init()` before the enable, and the
  matching INTERRUPT is NOT armed: the request and the interrupt are the
  same condition. Neither bit is UE-protected (33.8.4), which is what
  lets the vector drop and raise DMAR with the instance running.
- **THE LEVELS ARE THE RULE'S** (docs/design/dma.md): the receive engine
  arms at `UartOptions::rx_priority`, `very_high` unless the program
  ranks another channel above its ring - the FIFO and the shift register
  hold nine characters, and a channel starved past them loses the next
  one - and the transmit engine at `high`, a starved transmit only
  leaving the line idle. RM0444 10.4.4 alternates a memory-to-memory
  channel with any other requester, so one copy never starves the ring;
  two copies alternate with each other and do, and the ring at
  `very_high` beside the same pair loses nothing.
- **`dma_isr()`** is the body of whichever channel vector the engines
  report on; each engine reads only its own channel's flags. On the
  receive channel the ring's HALF and FULL marks arrive: the full one is
  a LAP, counted, and both at one entry count two, so a lap a vector held
  past half a lap missed is counted and skipped by the ring
  ([dma.md](../stm32g0/dma.md), "The circular receive: a ring the channel writes");
  either runs `harvest()`, whose
  edge `dma_isr()` returns - a stream with no silence is told twice a
  lap (200 bytes at 1 Mbaud across a
  64-byte ring read on the edges alone, none lost). A transmit
  completion is no edge, and neither is a transmit error: the block stays in
  the ring and goes out again, from its start, with the next write, and until
  then `dma_faults()` alone tells of it.
- **THE RECEIVE ENGINE RUNS A RING, NOT RUNS.** `init()` arms it in its
  circular shape over the whole receive ring's storage
  ([dma.md](../stm32g0/dma.md), "The circular receive: a ring the channel writes"): the channel writes the
  storage lap after lap and is never re-armed, the ring's producer index
  is its count register, and the receive ring is the consumer half of
  that, `util/ring.hpp`'s `HardwareRing`. A byte that lands is readable
  at once through `read_span()`, `read_byte()` and `read_bulk()`; a
  burst longer than the run to the end of the storage wraps with no CPU;
  and nothing is lost between runs, there being none (measured on the STM32G0B1RE: 60 bytes landing with the consumer away, all 60 read
  back, where a one-shot run to the storage's end delivered 22 and an
  ORE). The ring is ONE circular block, so `rx_size` is refused past
  32768 where the transport is named (CNDTR counts 65535).
- **What the consumer did not keep up with** - a lap written over its
  unread bytes, or a run written over while it was held - is counted by
  the ring and skipped, and `rx_overruns()` reports it (without an engine
  it counts a byte a full ring refused); `read_bulk()` does not count a
  run that came back torn, and `consume()` answers false for one.
- **`harvest()`** is what the two vectors run on a receive event, and
  nothing is published in it: it reads and clears the receive errors
  through ICR, starts again a channel a transfer error stopped (the ring
  cleared with it, its unread bytes gone with the abandoned lap, which
  `dma_faults()` counts), and reports the EDGE a ring with no publish
  step cannot give by itself ("The receive side" above). It stays a
  public verb and is idempotent. It costs 71 cycles with the consumer
  told and still reading and 106 on a drained ring (letter `o`).
- **A channel behind at the line's IDLE is asked after.** The edge is told at
  IDLE, and a channel ranked below busier ones may not have moved the burst's
  last characters by then: they would reach the ring with no flag to say so,
  and wait for the next burst. An entry for IDLE that finds RXNE standing
  therefore tells the consumer ahead of them, and each look of the consumer
  raises RXNEIE, so that the vector comes back while a character waits and
  tells again: one entry a look, none for a consumer that does not look. A
  drain on such an edge may find nothing. On a channel that keeps up it costs
  a load of ISR a burst (none where the kick reads it already), a store of one
  byte of RAM at IDLE, and a load and a test of that byte an entry and a look.
- **The errors are counted one by one**: EIE and PEIE enter `isr()` on
  each, the character it belongs to is not transferred (DDRE clear), and
  no clear reads RDR - measured: 64 slots with 4 breaks, 60 bytes
  delivered intact and in order, the frame-error counter 4, one entry
  each. What is traded away is the per-character attribution of a
  noise error: NE keeps its character, and under the engine nobody
  knows which. `isr()` never touches RDR where a receive engine is named:
  the channel owns RXNE.
- **`write_byte()` still nudges on a refusal** when a TX engine is
  present, because `print()` answers a false by trying for ever.
- **A block's start masks the CLAIM and nothing else.** The thread and
  the transmit channel's completion both start blocks, so `pump_tx()`
  takes the engine's busy flag (`DmaTxEngine::claim()`) under the
  platform's guard - seven instructions - and programs the channel
  unmasked: a free engine has no block in flight, so no completion,
  error or `consume()` can run under the five stores
  ([dma.md](../stm32g0/dma.md), "Two moments"). A `claim()` that finds the ring empty
  is given back.
- **In FIFO mode** - the default where the instance has one - the two
  requests are TXFNF and RXFNE (33.5.19's two notes): still one request
  a character, with the FIFO as slack in front of each channel, and the
  transmit threshold written but never armed. THE RECEIVE FIFO STAYS ON
  UNDER THE ENGINE, WITH A KICK: `isr()` drops and raises DMAR when an
  entry for the line's IDLE, a receive error or RXFT at seven eighths
  finds RXFNE still set - the cure for the STM32G0's FIFO wedge
  ([../stm32g0/usart.md](../stm32g0/usart.md), "The receive FIFO under a starved
  channel"), left out on the STM32H5 - and `rx_kicks()` counts it; over a channel starved
  rather than wedged the watch goes down at its second entry, the same finding. Without the FIFO
  (`.fifo = false`) there is nothing to wedge and nothing to watch.
- **The interrupt line is shared where the chip shares it** - on an STM32G0B1
  USART3 to USART6 with LPUART1, USART2 with LPUART2. A port holds its line
  from `init()` to `release()` through `StLine` (`brio/st/chip.hpp`), a count
  per line: it is enabled while any port on it is up, and a port that comes up,
  comes up again or is released leaves the others' interrupts alone. The
  program's vector calls the `isr()` of each port on the line; that of a port
  released reads a block whose clock gate is closed, and finds no flag.
- **`release()` stops the instance before its channels**: 10.4.5 stops a
  circular transfer by stopping the peripheral's requests first, a ring
  having no idle moment of its own. The channel's count outlives its stop, so
  `release()` empties the receive ring by moving the reader to that count:
  `rx_pending()` is 0 and `read_byte()` false on a released port.

## The suite

One suite judges the driver for every chip that carries the block:
`test/st/usart_v4_suite.hpp`, over the instruments of
`test/st/usart_v4_tools.hpp`. It is written against the block's description,
the manual's and the registers', and it asks nothing of the core that runs it:
a frame is sent when the one before has been read, a time is known between two
looks at a counter and judged only where the looks are close enough, and what
the core costs is printed and fails nothing. **It passes on
the block's model and on an STM32H562.**

Its link is two instances of one chip, both of the full class, crossed: TX on
RX each way, and the first one's CTS on its own RTS. A letter is one group of
verdicts, and on a board one command key of the console:

| Letter | What it judges |
|---|---|
| `a` | the registers after a reset, and the bits each verb writes and takes back |
| `b` | what is refused while UE is set, and beside another mode; the divisor's arithmetic |
| `c` | the divisor on the wire: both oversamplings and the prescaler, eighteen settings timed, and a kernel clock of its own |
| `d` | frames of every length, parity and stop, both ways |
| `e` | the bit order, the three inversions, the pads swapped |
| `f` | parity, framing and overrun errors, each beside its character; a break |
| `g` | the FIFOs: their depth, their thresholds, the overrun and its disable |
| `h` | the idle line, the receiver time-out, a character match, the end of a block |
| `i` | mute mode, left by an idle line and by an address of 4 or 7 bits |
| `j` | auto-baud, its four patterns, and one it cannot measure |
| `k` | LIN: the break sent, and detected at both lengths |
| `l` | RTS and CTS; the driver enable with its two times, TC at the end of the second, a word written during it |
| `m` | the synchronous master: its clock's pulses, polarity, phase and last bit, read on the pad |
| `n` | IrDA both ways, the pulse's width in normal and low-power mode |
| `o` | a smartcard on one wire: the guard time, a NACK, its retries and their end |
| `p` | the transport: a stream both ways, the transmit edge, `tx_idle()` |
| `q` | the transport in its other shapes: no FIFO, each pace, seven bits with parity, one wire |
| `r` | what the transport loses and says so: a consumer that stops, a late vector, bad frames |
| `s` | the transport on the DMA engines: the entries it costs, the vectors held off for a lap and a half, what an error does to the receive ring |
| `t` | `set_baud()`: what it answers while a byte is on its way or a character waits in the receiver, and the change under the DMA engines with characters unread |
| `u` | `release()`: the registers, the pads and the clock it leaves; under a block and a stream; `init()` over DMA requests left standing behind a closed clock gate |
| `v` | the wake-up flag, source by source, with the core awake |

The low-power UART's four letters, `1` to `4`, are run by the same program
([lpuart_v4.md](lpuart_v4.md)). A letter that needs what a chip or a board has
not got - the flow-control pads, the DMA engines, a wake line - says so on the
console and judges nothing.

**On a PC** the wires, the DMA and the interrupts are simulated too, and the
model of the block (`brio/host/sim_usart_v4.hpp`) puts every bit on the pad
and samples it at the instants 33.5.6 gives. It is written from the manual,
and from a measurement where the manual is silent, which it says. The suite
runs on it at six core speeds, from a register access a cycle to one every two
hundred, and the model lists each rule of the manual the driver breaks on the
way: one is a failure, but for the two that letter `u` breaks on purpose. The
receiver tells a character at the end of its stop bit or up to a sixteenth of a
bit after ("The receiver's deferred report" below), and the suite runs at both
ends of that. It runs once more over a table like the STM32H5's, with no wake
line and no kick, once with the pads held low while UE is down, as an
STM32G0B1 was measured to do, and forward, back and each letter twice with no
power-on between. Beside the letters the program stages what no board
can: noise inside a bit, a DMA channel that fails or is starved, a receive
ring whose vectors are held off for 0 to 200 characters, a channel that moves
a burst after the line fell idle, two ports on one interrupt line, a kernel
clock that is off, a byte written at every instant of the frame before it, the
instances that lack a mode. What this proves is the driver against the
description, not the silicon.

The suite's own strength was measured by breaking the driver on purpose: of 112
changes, each in a place a person gets wrong, the suite and those cases tell
111. The last drops the wait for TEACK before the infrared link's pad is handed
to the block: the manual does not say what the pad shows until then, so the
model shows no difference.

```bash
(cd test && cmake --preset host && cmake --build --preset host --target test_st_usart_v4)
build-cmake/host/test_st_usart_v4
```

**On a board** the suite is the application `test_st_usart_v4` of the family's
project. It wants three jumpers - the first instance's TX to the second's RX,
its RX to the second's TX, its CTS to its own RTS - and leaves the first
instance's CK and the low-power UART's TX to themselves, both read back by the
program. The jumpers are the nets `tx_rx`, `rx_tx` and `cts_rts` of the board's
table of wires (`test/st/nets_<family>.hpp`), which has their pads. `brio flash` writes it, and
`brio run <board> z` runs every letter and counts the verdicts.

**What it leaves out** is under "Not covered yet".

## What it costs

Measured on the STM32G0B1RE at 64 MHz and two flash wait states; the STM32H5's
and the STM32G4's figures are on their pages, and where the interrupt bodies
run from is on [the STM32G0's](../stm32g0/usart.md), "Where the hot paths run
from".

`UartOptions` is one trailing template argument with a default (a
non-type template parameter, a constexpr struct), and every member of it
is tested with `if constexpr`, so a feature a program does not name
compiles to nothing.

**The default is the FIFO, where the instance has one.** With `fifo`
unstated the task turns it on (`fifo_mode`), the receiver rides RXFT
at half the FIFO with the time-out for the tail ("The receive side"
above) and the transmitter rides TXFT at "TXFIFO becomes empty". Each refill reads the ring as a RUN - the
contiguous characters `read_span()` hands over, stored while TXFNF
stands and released with one `consume()` - so the release image's
per-character loop is eight instructions (`ldr` ISR, `tst`, `bne`,
`ldrb`, `adds`, `str` TDR, `cmp`, `bne`), and a ring found empty is
disarmed in the same entry. It costs 124 bytes of flash in the console
image over `.fifo = false`. Measured on the Nucleo-G0B1RE at 115200 (`bench_stm32` letter
`p`, a print of 4096 bytes, wire-bound either way at `x` = 1.00):

| transmitter | USART2 entries | cycles an entry | cycles a character |
|---|---|---|---|
| `.fifo = false`, TXE | 4098 | 109 | 109 |
| FIFO, `tx_threshold = none`, TXFNF | 4096 | 183 | 183 |
| the default, FIFO, TXFT at empty | 515 | 295 | 37.1 |
| the same, the task `InRam` | 515 | 275 | 34.5 |

(stamps included: the bench meter's own 42 cycles an entry.) TXFNF
pacing is the trap the middle row shows: under a long print the FIFO
stays full and every character that leaves frees one place and costs one
entry, each carrying the run's bookkeeping for a single character - the
FIFO bought nothing and the entry got dearer. The 515 are 512 refills of
eight and three at the print's start: the first byte goes
straight through the idle FIFO into the shift register and the vector
is entered once more to find the transmitter disarmed, and the second,
pushed before the first has left, goes out alone - 2, 5, 35 and 515
entries for prints of 1, 16, 256 and 4096 bytes. The receiver gains
nine characters of slack where it had one. The transmitter's slack is
one frame per refill - a handler later than that leaves the wire idle
for the difference, which costs time and no data - and `tx_threshold`
buys more: a code below 101 refills before the FIFO runs dry, and so
more often, and `none` keeps up to seven characters queued at the price
of an entry per character.

One shape keeps the baud arithmetic from growing images that do not use
it: `usart_brr()` and `usart_brr_over8()` are SIBLING VERBS. Spelling them
as one verb with a `bool over8 = false` third argument costs forty
bytes in an image that never passes it, although the folded code for
`false` is identical.

## Bench findings

The figures were taken apart from the suite above, but where they say so. The
STM32G0's measurements, the widest, are on [its page](../stm32g0/usart.md),
the STM32H5's on [its own](../stm32h5/usart.md) with a second board at the far
end, and the STM32G4's, a console and its cost, on [its
own](../stm32g4/usart.md). Two of the STM32G0's are the reason for a line of
code: the error flags cleared before the RDR read that pops their entry, and
WUF's re-entry when nobody clears it ("What the silicon does").

### TC under the driver enable

On the STM32H562RG, USART2 at 4096 cycles a bit with its kernel clock at
250 MHz: TX, DE and TC read in one loop, a look every 30 to 50 cycles, each time
counted from the write into TDR.

| DEAT, DEDT | the start bit begins | DE falls and TC rises | 10 bits and DEDT after the start bit |
|---|---|---|---|
| 0, 0 | 42 | 41 014 | 41 002 |
| 31, 0 | 7994 | 48 930 | 48 954 |
| 0, 31 | 40 | 48 961 | 48 936 |
| 31, 31 | 7994 | 56 890 | 56 890 |

DE is up at the first look after the write, so the start bit comes DEAT sample
times of 256 cycles after it, and nothing is added. DE and TC move in the same
look or in two that follow each other, at every pair tried and under OVER8 too.
A word written during DEDT, 31 sample times each way: DE stays up, TC stays down,
and the second start bit begins at 64 820, the 62 sample times after the first
frame's end.

LPUART1 of the same chip does the same with TC, in its own unit
([lpuart_v4.md](lpuart_v4.md)).

### The receiver's deferred report

ON A GAPLESS STREAM FROM A FASTER SENDER, THIS USART NOW AND THEN DEFERS
ITS REPORT OF A CHARACTER. RXFNE (RXNE with the FIFO off) rises at the
end of the character's stop bit or, in some frames, some 7/16 of a bit
after the NEXT character's start edge (6/16 under OVER8), the frame on
time on the wire. A program that stamps characters when RXFNE rises
reads such a stamp late by up to half a bit, and a span between two
stamps errs by as much. It is the block's: the STM32G0B1CB's USART1 and
the STM32H523CE's USART2 do it alike, each receiving from the other
board (one die of each part measured).

MEASURED, with the two boards joined. The far one blasts frames back to back, and one polled loop
stamps both the start bit's falling edge, read from the receive pad's
input register, and RXFNE, on a counter of the USART's kernel clock,
each stamp trailing its event by one turn of the loop (some 30 cycles at
64 MHz on the STM32G0, 30 to 40 at 250 MHz on the STM32H5). Each leg first
times the sender's bit from its start edges, then sets the receiver's
divisor to that bit times the ratio asked, and prints the ratio as
measured over all its frames, the divisor's quantization included. Every
count below is over every frame of the leg; s is the receiver's bit
against the sender's, measured, and the predicted share 160 x s (80 x s
under OVER8) is the rule the counts follow:

| leg: 9600 8N1, OVER16, counting, unless named | frames | STM32G0B1CB receiving: s, deferred | STM32H523CE receiving: s, deferred | 160 x s |
|---|---|---|---|---|
| at the sender's bit | 100 000 | -269 ppm, 146 | -74 ppm, 721 | - |
| a thousandth slower | 100 000 | +936 ppm, 14 963 | +1000 ppm, 15 977 | 15.0 %, 16.0 % |
| three thousandths slower | 100 000 | +2947 ppm, 46 996 | +3016 ppm, 48 078 | 47.2 %, 48.3 % |
| a thousandth faster | 100 000 | -1123 ppm, 0 | -982 ppm, 0 | - |
| three thousandths faster | 100 000 | -3099 ppm, 0 | -3168 ppm, 0 | - |
| a thousandth slower, every frame 0xFF | 20 000 | +1048 ppm, 3352 | +960 ppm, 3072 | 16.8 %, 15.4 % |
| a thousandth slower, the sender alone at 8N2 | 20 000 | +1052 ppm, 0 | +1102 ppm, 0 | - |
| a thousandth slower, the receiver alone at 8N2 | 20 000 | +913 ppm, 2923 | +807 ppm, 2581 | 14.6 %, 12.9 % |
| a thousandth slower, the FIFO off | 20 000 | +969 ppm, 3101 | +717 ppm, 2293 | 15.5 %, 11.5 % |
| a thousandth slower, OVER8 | 20 000 | +1029 ppm, 1647 | +1118 ppm, 1785 | 80 x s: 8.2 %, 8.9 % |
| three thousandths slower, OVER8 | 20 000 | +2971 ppm, 4741 | +3093 ppm, 4932 | 80 x s: 23.8 %, 24.7 % |
| 4800, a thousandth slower | 20 000 | +985 ppm, 3154 | +1036 ppm, 3311 | 15.8 %, 16.6 % |
| 19200, a thousandth slower | 40 000 | +1193 ppm, 7630 | +892 ppm, 5699 | 19.1 %, 14.3 % |
| 115200, a thousandth slower | 40 000 | not resolved: a turn of the loop is nearly a sixteenth of a bit there (some 30 cycles at 64 MHz, 0.47 us, against 0.54 us), SysTick's handler lengthens one, and the delays spread 624 to 679 64ths | +1153 ppm, 7351 | 18.5 % |

At every rate up to 19200 on both receivers, and at 115200 on the
STM32H523CE: no frame came late on the wire (a start edge off its ten
bits from the one before by more than an eighth of a bit and two turns
of the loop); every deferred report fell after the next start edge,
none before it; and counted in whole 64ths of the receiver's bit after
its own start edge, every report, on time or deferred, fell in the bins
638 to 669 at 4800 and 9600 on both receivers and at every rate on the
STM32H523CE (the on-time ones 638 to 645 under OVER16, 639 to 648 under
OVER8; the deferred ones 665 to 669 and 661 to 664): two reports part
by under half a bit. At 19200 the STM32G0B1CB's reached the bin 670,
where one turn of its loop is 0.8 of a 64th: the instrument's two
stamps, not the receiver, account for the 64th past the others. The
deferred report fell 6.82 to 7.67 sixteenths of a bit after the next
start edge under OVER16, 5.90 to 6.71 under OVER8. The deferred frames
come regularly, some 1 / (160 x s) frames apart: 4 to 16, most 6, at
+936 ppm on the STM32G0B1CB; 3 to 12, most 6, at +1000 ppm on the
STM32H523CE; 1 to 3, most 2, at some +3000 ppm on both. Near parity
the gaps run from 2 to thousands. Windows of three consecutive frames
with two deferred: 5 and 14 in 99 900 near parity, 41 015 and 44 246 at
+2947 and +3016 ppm, none at a thousandth, none at three thousandths
under OVER8.

WHAT THE MANUALS STATE (RM0444 33.5.6 and RM0481 56.5.7, "USART
receiver", the same text):
"The start bit is confirmed (RXNE flag set and interrupt generated if
RXNEIE = 1, or RXFNE flag set and interrupt generated if RXFNEIE = 1 if
FIFO mode enabled) if the 3 sampled bits are at 0 (first sampling on the
3rd, 5th and 7th bits finds the 3 bits at 0 and second sampling on the
8th, 9th and 10th bits also finds the 3 bits at 0)"; "The start bit
detection sequence is the same when oversampling by 16 or by 8"; "1 stop
bit: sampling for 1 stop bit is done on the 8th, 9th and 10th samples";
and, for two stop bits, "The RXNE flag (RXFNE if the FIFO mode is
enabled) is set at the end of the first stop bit". No sentence of either
chapter describes a report deferred past the next start edge.

INFERRED, not shown: the share 160 x s is the rate at which the start
edges walk across the receiver's sample clock, a frame of the sender's
ten bits being 160 / (1 + s) of the receiver's sixteen-a-bit ticks (80
under OVER8), so the deferral would strike once each time an edge's
place on that clock wraps - which fits the counts and the regular gaps,
and does not say why it strikes with the receiver slower alone. The
deferred instant matches no sample that 56.5.7's note names within the
instrument's resolution: it is neither the stop bit's end nor the 10th
sample, where the note confirms a start bit, and it straddles the 7th
and 8th samples, the end of the first sampling and the start of the
second. Under OVER8 the instant sits a sixteenth earlier, 6/16, which
nothing in either chapter derives: unexplained.

What it costs a program: a span between two stamps of RXFNE errs by up
to half a bit, at any ratio where the receiver runs slower, or near
parity, in a share
that grows with the parting; the median of three stamps at each end
takes it off when the deferred frames
are sparse, and not when two of three are deferred. A program that
judges a rate this way charges it whole: half a bit at each end.

## Not covered yet

Driver gaps, each with its reason:

- **The synchronous slave** (CR2.SLVEN, DIS_NSS, the underrun flag UDR): the
  register's fields are described and the resource writes them, no task uses
  them, and the model refuses the mode.
- **A synchronous link's data path**: the master's CK, its polarity, phase and
  LBCL are judged on the pad; a link needs a second node on CK, TX and RX.
- **The LIN protocol layer** (identifiers, checksums, a second node): the
  break is sent, detected and timed; the layer above is an application's.
- **A gap in a run the epoch did not move for**, under a receive engine: an
  overrun is counted when it is seen and the FIFO's characters ahead of it are
  still to come, so a consumer that looks in between sees `rx_skips()` move at
  that look and not at the run that holds the gap. Moving the epoch again at
  each look until the channel has passed the FIFO's nine characters takes off
  most and not all, measured on the STM32G0B1, and why it leaves those is not
  known.
- **`overrun_disable` with the paced receiver delivers nothing.** OVRDIS makes
  the receiver bypass its FIFO (33.8.4), so the FIFO's threshold never
  rises and the transport waits for it: a port that sets the option states
  `.rx_threshold = none` beside it. Nothing refuses the pair.
- **DMAR and UE fall in the other order at `release()`.** 33.8.1 asks for the
  DMA channel to be disabled before UE is cleared; `release()` clears UE
  first, and so do `set_baud()` and a dynamic clock's `commit()` with a
  receive engine running, which leave the channel armed ("A change of rate"
  says why). Letters `t` and `u`
  judge both on the engines, with characters unread and with a block under
  way.
- **A crystal's failure loses what the receiver held.** `fail_over()` cannot
  wait for the FIFO as `set_baud()` does: up to nine characters are gone, and
  no count tells of them.

Not judged by the suite, and so without a repeatable proof on this driver:

- **The wake from Stop.** The suite judges the flag, its three sources and its
  interrupt with the core awake. Stop itself needs the family's power driver:
  on the STM32G0 letter `k` of `test_stm32_sleep` judges it
  ([../stm32g0/pwr.md](../stm32g0/pwr.md)), and has not run. The STM32H5's and
  the STM32G4's tables state no wake line yet, and `wake_from_stop` does not
  compile there.
- **A second chip at the far end**: two crystals that part, the widest rate a
  receiver follows, a stream at the block's fastest rate. The two instances of
  the suite share a clock. The measured limits are on the families' pages.
- **A receive FIFO behind a starved channel on silicon**: the wedge and the
  kick are judged on the model, which does what an STM32G0B1 was measured to
  do. Whether the STM32G4 wedges at all is not known: its table takes the kick
  because its DMA controller is the STM32G0's.
- **The stop bit's glitch** (ES0548 2.11.1 and its fellows), staged and
  measured on the STM32G0B1 once; the suite does not stage it.
- **LIN on an instance with no FIFO**, a basic USART of the STM32G0 having
  none of the modes; and the pads swapped (SWAP) together with the single wire
  or the smartcard mode, whose meaning on silicon was not measured.

Implemented and not run on a board in this form: everything, until a board has
run the suite.
