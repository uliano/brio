# I2C (STM32H5)

This document is for a programmer who needs devices on an I2C bus - a
sensor, an EEPROM, a converter, several of them sharing two wires through
the bus arbiter ([design/i2c-bus.md](../design/i2c-bus.md) is the model) -
or this chip answering on such a bus as a target. The STM32H5's I2C counts
the bytes of a transfer and sends the STOP or the repeated START itself, so
a tenure (one START to its STOP) costs an interrupt a data byte and nothing
for its frame. `brio/stm32h5/i2c.hpp` holds it in three layers: `I2c<n>`,
the instance, one verb per register fact; `I2cHost<n, pins, TxEngine,
RxEngine>`, the host task `util/i2c_bus.hpp` drives, whose Request carries
every family's fields by name; and `I2cClient<n, pins>`, the target. I3C
(RM0481 ch. 54) is another block and not driven here.

The smallest use, a register read behind the arbiter (an excerpt: `P` is
the platform, `clock` the board's clock tag after its `init()`, `Device`
the requester's active object, `reg` and `value` its buffers, static
because they are lent until the reply):

```cpp
constexpr brio::I2cPins bus_pins{
    .scl = {'B', 6, brio::PinFunction::af4},   // I2C1_SCL (DS14258 table 15)
    .sda = {'B', 7, brio::PinFunction::af4},   // I2C1_SDA
};
using Bus = brio::I2cHost<1, bus_pins>;
using Arb = brio::I2cBus<Bus, P, 4, brio::BusPassThrough, brio::ticks_from_ms<P>(20)>;

if (!Bus::init(clock)) { ... }               // the HSI's 32 MHz the kernel clock

static uint8_t reg = 0x0F;
static uint8_t value = 0;
brio::post<Arb>(Bus::Request{
    .addr = 0x1D,
    .tx = brio::lend<brio::Lease::reply>(&reg), .tx_len = 1,
    .rx = brio::lend<brio::Lease::reply>(&value), .rx_len = 1,
    .reply = brio::reply_to<Device, brio::I2cDone>(),
    .speed = brio::I2cSpeed::fast_400k,
});

extern "C" void I2C1_EV_IRQHandler() {
    if (Bus::isr()) { brio::post<Arb>(brio::TransferDone{Bus::status()}); }
}
extern "C" void I2C1_ER_IRQHandler() {
    if (Bus::error_isr()) { brio::post<Arb>(brio::TransferDone{Bus::status()}); }
}
```

The register index goes out, a repeated START turns the bus round and the
value comes back in one tenure, two interrupts in all (the transfer
complete that turns it round, the STOP that ends it); `Device` receives an
`I2cDone` whose status is `i2c_ok`, `i2c_nack_addr`, `i2c_nack_data`,
`i2c_arb_lost`, `i2c_rejected` or `i2c_timeout`.

What decides correctness even there:

- **The kernel clock.** The rate divides the instance's kernel clock, not
  the core's: the HSI after its divider by default, 32 MHz under every
  clock task but an `hsi` one, on which all three speeds are offered. The
  250 MHz PCLK makes Fm and Fm+ but not Sm against the standard's worst rise
  time (the setup delay's four bits run out: "The kernel clock"), and the
  CSI's 4 MHz makes Sm alone. A speed the kernel cannot make is refused,
  `i2c_rejected` with nothing on the wire; `speed_ok()` says which.
- **Two vectors.** Each instance has an event line and an error line, and
  both bodies must be bound: a lost arbitration arrives on the error line
  alone.
- **The pads**, named with the AF DS14258's tables give the signal there:
  on the STM32H562 and H563 a wrong one does not compile; elsewhere the
  number is the program's word. They are configured open drain with no
  pull; the pull-ups are the board's.
- **The buffers are lent** until `I2cDone` arrives, and a bus with no
  timeout can be stopped for good by a device that holds a line
  ([design/i2c-bus.md](../design/i2c-bus.md), "The per-bus timeout").

## Documents of record

| Document | What is used |
|---|---|
| RM0481 Rev 6, ch. 53 (I2C) | 53.3 table 578 (the four instances); 53.4.3 (the kernel clock's conditions); 53.4.5 (the filters, the setup and hold inequalities, tables 581 and 582); 53.4.6 (the PE reset); 53.4.7 (the stretches, the byte counter, table 583); 53.4.8 (the target, NOSTRETCH, byte control); 53.4.9 (the controller, tSCL, table 584, the 10-bit sequences); 53.4.10 (tables 585 and 586); 53.4.11..53.4.13 (SMBus, tables 588..591); 53.4.16 (the wake from Stop); 53.4.17 (the errors); 53.5..53.7 (low power, table 593's two lines, DMA); 53.9 (the registers) |
| RM0481 Rev 6, ch. 11, 14, 16 and 18 | 11.8.29 and 11.8.32 (the gates), 11.8.43 (RCC_CCIPR4, I2CnSEL); 14.5.9 (SBS_PMCR's PBx_FMP); the GPDMA and table 142's requests ([dma.md](dma.md)); table 157's wake-up lines ([exti.md](exti.md)) |
| DS14258 Rev 6 | tables 15 and 16 (the alternate functions, 38 I2C cells extracted into `brio/stm32h5/device_tables.hpp`); the pin table's FT_f structures; table 21 (the kernel clock's ceiling); 5.3.33 and table 111 (tAF, 50 to 160 ns) |
| ES0565 Rev 9 | 2.14.1 (the setup-time sampling fault, its 4 / 10 / 20 MHz floor), 2.14.2 (a spurious bus error in controller mode), 2.14.3 (SDA held after an SMBus time-out in target mode) |
| ST's HAL v1.7.0, `stm32h5xx_hal_i2c.c` | read as the oracle of shape and cost, never copied ("The engine against the chapter") |

## What the silicon does

- **Four instances of one design** (table 578: every feature in every
  column): I2C1 and I2C2 on every part, I2C3 from the H523/H533 on, I2C4
  on the H562/H563/H573 and the H5Ex/H5Fx. Each has an event line (RXNE,
  TXIS, STOPF, TC, TCR, ADDR, NACKF) and an error line (BERR, ARLO, OVR,
  PECERR, TIMEOUT, ALERT), table 593.
- **The register file is the STM32G0's I2C plus three bits of I2C_CR1**:
  STOPFACLR (31), ADDRACLR (30) and FMP (24). Every other field of the ten
  registers has the same position and meaning, the device headers' I2C
  macros differing in those three alone. An IP stratum is factored only
  where two families' register descriptions are identical, so this driver
  is the STM32H5's own.
- **Out of reset** every register reads 53.9's values (ISR 0x1, TXE alone),
  and the three new bits take a write and read back (letter a).
- **PE protects what 53.4.5 says it does**: a TIMINGR write and a DNF or
  ANFOFF write under PE are ignored by the silicon (letter a reads the old
  values back); the resource refuses them.
- **The byte counter frames the tenure** (53.4.7). NBYTES with AUTOEND
  sends the STOP itself; AUTOEND clear raises TC with SCL stretched, and a
  START set there is the repeated START (53.9.2). A NACK makes the
  controller send the STOP by itself.
- **The stretches** (53.4.7). A controller receiver's SCL stretches only when
  a byte completes while RXNE still stands; a transmitter's when TXDR is
  empty after the acknowledge. So a target that is slow to read stretches
  the bus from the second byte on, and one slow to write from the first
  (letter s: eight holds in a write of eight, nine in a read).
- **A 10-bit header nobody acknowledges ends at one NACK and its STOP**, as
  a 7-bit address does (letter t). 53.4.9 says the controller "keeps
  resending the target address in a loop until the first address byte ...
  is acknowledged"; on revision X it does not.
- **The two automatic clears** (53.9.1) are target-mode features. With
  ADDRACLR the address match never stands and stretches nothing, so a
  target with one address can move its data on the GPDMA with no CPU
  action (letter u: two writes land whole with no flag touched; without it
  the match holds SCL until the target lets go). With STOPFACLR a NOSTRETCH
  target that leaves STOPF to the hardware does not underrun the next
  tenure's first byte (letter u: OVR without it, none with it; TXDR's byte
  goes out in both, as 53.4.17 says).
- **The Fm+ drive is the instance's** (I2C_CR1.FMP). SBS_PMCR's
  PB6_FMP..PB9_FMP are for a pad "not used by I2C peripheral ... to drive a
  LED" (14.5.9). Every SCL and SDA cell of DS14258's tables sits on an FT_f
  pad, so every pad an I2C can take has the 20 mA drive.
- **Wake from Stop** needs the HSI or the CSI as the kernel clock, DNF 0
  (WUPEN is refused by the silicon otherwise, letter b reads it) and
  stretching (53.4.16); the wake-up lines are the EXTI's direct lines 21,
  22, 23 and 52, unmasked out of reset. An address match wakes a Stop at
  SVOS3, the match holding SCL until it is answered after the clock is back
  (letter x).

## The silicon's offer, and what this driver takes

| What the chapter offers | Here | Why |
|---|---|---|
| NBYTES and AUTOEND: the hardware counts the bytes and sends the STOP | used | every shape but a write a read follows runs with AUTOEND; the frame costs the STOPF entry alone |
| AUTOEND clear and TC: the repeated START | used | a write-then-read's write half ends on TC, and one CR2 store with START turns it round (a store raising AUTOEND first would ask for the end) |
| RELOAD and TCR, transfers past 255 bytes | the resource's | the shared Request's lengths are a byte; `reload()` serves a program that needs more, and target byte control |
| TXDR loaded before the START | used, under either mechanism | TXE stands at rest and TXDR moves to the shifter at the address's acknowledge (53.4.7), so the first byte's TXIS never rises: a write of N takes N - 1 data entries, a write of one starts no channel. No erratum asks for it on this part; it is taken for its cost |
| A read's last byte at STOPF | used | RXIE goes down after the second-to-last byte; the last, which the controller NACKs and follows with the STOP, waits in RXDR for the entry that ends the tenure |
| NACKIE | declined | every NACK is followed by the STOP the controller sends itself; the STOPF entry reads NACKF |
| ADDRACLR, STOPFACLR | declined by the host, offered on the client | STOPF is the host's completion edge and the one entry that reads a NACK; ADDR never rises in controller mode. On a target: `I2cClient::auto_clear()` (letter u) |
| FMP | offered (`fast_plus_drive()`) | the program's to raise for a Fm+ bus; not gated by PE. SBS's PBx_FMP are a GPIO's (14.5.9) and not written |
| The DMA requests (table 142) | used | two engines on any GPDMA channels, both at `low_weight_high` (a starved channel stretches SCL and loses nothing, [design/dma.md](../design/dma.md)), armed for their errors alone: a tenure costs the I2C's interrupts and no GPDMA one |
| The kernel-clock multiplexer | the PCLK, the HSI, the CSI | the PLL's R output (code 01) is not run by the clock task |
| The analog and digital filters | offered (`I2cFilters`) | both enter the timing arithmetic |
| NOSTRETCH, SBC, OAR2's masks, the general call | the client's and the resource's | target features; the host's Request refuses address 0x00 with the reserved range |
| 10-bit addressing (ADD10, HEAD10R, OA1MODE) | the resource's and the client's | the shared Request's address is seven bits on every family (design/i2c-bus.md); letter t runs the three 10-bit sequences on the resource against a 10-bit client |
| PEC, the SMBus addresses, the alert, the three time-outs | the resource's | no SMBus device on the bench; `timeouts()`, `pec_byte()`, `pec()` and `I2cConfig`'s bits, with the time-out arithmetic pinned against tables 589..591 |
| The wake from Stop (WUPEN) | the client's (`wake_from_stop()`) | checked against its three conditions |
| DBG_I2Cn_STOP (53.8) | declined | it freezes the SMBus time-outs under a halted core, which no task here arms |

## Types and verbs

`I2c<n>` (n = 1..4 where the header declares it; refused by name on the
H503 and the H5Ex/H5Fx): `regs()`, `event_irq`, `error_irq`, `exti_line`,
`dma_rx_request()`/`dma_tx_request()`, `bus_clock()`, `reset()`, `apb()`,
`kernel_clock()`; `enable()`, `disable()` (PE written 0 and read back),
`cycle()` (53.4.6's whole sequence); the PE-gated `configure(I2cConfig)`,
`timing()`, `filters()`, `no_stretch()`; `byte_control()`,
`general_call()`, `fast_plus()`, `auto_clear()`, `wake_from_stop()`;
`addresses(I2cAddressConfig)`; `transfer()`, `transfer_now()` (CR2 with
START in one store), `start()`, `stop()`, `reload()`, `nack_next()`,
`pec_byte()`, `pec()`; `data()`, `flush_tx()`, `raise_txis()`; `flags()`,
`clear()`, `busy()`, `host_reads()`, `matched_address()`; `interrupt()`,
`enables()` (the nine enables in one store), `pending_events()`,
`pending_errors()`; `dma_transmit()`, `dma_receive()`; `timeouts()`;
`release()`. Setup verbs and the owning task's, plain register accesses.

`I2cPins` names `scl`, `sda` and, for the SMBus alert, `smba` (each a
`PinSel`), and `speed`, the slew class of the pads, medium by default.
`i2c_pins_valid(n, p)` checks each named pad's bonding and, on the
H562/H563, DS14258's cell for the signal.

`I2cHost<n, pins, TxEngine = NoDmaEngine, RxEngine = NoDmaEngine>`:

- `Request` - `addr`, `tx`, `tx_len`, `rx`, `rx_len`, `reply`, `speed`,
  `engine`; 28 bytes.
- `init(clock, kernel = I2cClock::hsi, filters = {}, bus = {})` - main
  context, after the clock task; false when no speed is reachable, the
  kernel code is not offered or the CSI does not start.
- `start(r)` - the arbiter's call. False when the wire moves (the vectors
  end the tenure); true for a refusal (`i2c_rejected`: a speed the kernel
  cannot make, an address outside 0x08..0x77, `dma` with no engines) or a
  START left standing (`i2c_bus_error`).
- `isr()`, `error_isr()`, `dma_isr()` - the bodies of the event line, the
  error line and the channels; each true on the tenure's end.
- `status()`, `speed_ok(s)`, `scl_hz(s)`, `timing_of(s)`, `kernel_hz()`,
  `reference_hz()`, `fast_plus_drive()`, `idle()`, `spurious_bus_errors()`,
  `claim_smba_pad()`, `rebase(hz)`, `unstick()`, `recover()`, `release()`,
  `has_dma`.

`I2cClient<n, pins>`: `init(clock, I2cAddressConfig, speed, kernel,
filters, no_stretch)` (the speed is the row the target's delays are
solved for, not a rate); `general_call()`, `byte_control()`,
`auto_clear()`; `addressed()`, `host_reads()`, `matched_address()`,
`answer_address()`, `data_ready()`, `take()`, `data_wanted()`, `give()`,
`flush()`, `answer_byte()`, `stop_seen()`, `clear_stop()`, `host_nacked()`,
`clear_nack()`, `overrun()`, `clear_overrun()`, `flags()`, `clear()`;
`smbus_timeout_release()` (ES0565 2.14.3's sequence); `wake_from_stop()`;
`isr()`, `error_isr()`, `interrupt()`, `kernel_hz()`, `release()`.

The timing arithmetic is free functions: `i2c_timing_for(kernel_hz, speed,
filters, bus)` solves 53.4.5's conditions for a register value (nullopt
when the kernel cannot make the speed), `i2c_scl_hz()` prices one,
`i2c_setup_ok()`, `i2c_hold_ok()`, `i2c_hold_upper_ok()` judge a
hand-written word, `i2c_timeout_code_for()` and `i2c_timeout_us()` are the
SMBus time-outs both ways.

## The engine against the chapter

**The pump**, read in the release disassembly: the event entry loads CR1
and ISR once and masks the flags by the enables; a received byte is about
twenty instructions (the byte stored, the position advanced, RXIE taken
down at the second-to-last), a transmitted one about ten, every field one
offset from one base register, no call. The STOPF entry settles the last
byte, reads NACKF, writes the idle enables in one store, sweeps the flags
and flushes TXDR when a refused byte stands there.

**What it costs the core** (letter k, at Fm+ from the main loop's stolen
cycles, so every entry and exit counts; ten runs on each board): a byte b
= 102 cycles written (106 in a run of the forty) and 99 read; the fixed
part of a pumped half F = 623 to 634 cycles for a write (487 to 488 in the
runs with b at 106) and 490 to 497 for a read (`start()` and the STOPF
entry); the engines' whole cost E = 534 to 568 cycles for a write of 8 bytes
and 557 to 566 for 32, 529 to 551 for a read of 8 and 553 to 569 for 32 -
the beats' bus accesses meeting the loop's add a few cycles with the length.
With design/i2c-bus.md's inequality E - F <= (N - 1) x b - the pump taking
no entry for a write's first byte nor a read's last - the engines cost the
core less from one byte written (their E under the pump's F in 36 runs of
40, from two in the other four) and from two read. At 250 MHz a byte at Fm+
is 2250 core cycles, so the pump never stretches the clock: a 32-byte
tenure on the pump is as long as on the engines within 1000 cycles (in the
runs, within 60).

**One interrupt a half on the engines.** Both channels are armed for
their errors alone; the STOPF entry asks the receive channel one load
(CxCR.EN, which falls when the block is in memory) and `settle_late_read()`
takes a channel still running there. A write ends in one interrupt, a read
in one, a write-then-read in two (TC, STOPF) - under twelve copy engines
too (letter j).

**The vendor's library**, read before this engine was written:
`HAL_I2C_Master_Transmit_IT` arms NACKIE and loads no byte before the
START, so a write of N takes N + 1 entries and a NACK one of its own; its
`I2C_Master_ISR_IT` reads ISR and CR1 through a function pointer behind a
lock. Its DMA path ends a transfer in two interrupts, the channel's
completion and then STOPF. Here a write of N takes N entries on the pump
and one on the engines.

**The address NACK** is named at STOPF from two facts: TXE clear (a byte
still stands in TXDR) and no TXIS served - the pump's position still
one, or under `dma` the transmit channel's source count still at its
length, its first read gated by the request (RM0481 16.4.11).

## The kernel clock

`init()` takes the kernel: `I2cClock::hsi` (the default: the HSI through
HSIDIV, 32 MHz under every clock task but an `hsi` one; the bus rate stays
put when the core's moves, and it is a clock the wake from Stop takes),
`I2cClock::pclk` (APB1's for I2C1 and I2C2, APB3's for I2C3 and I2C4: 4 ns
of resolution at 250 MHz, within DS14258 table 21's ceiling at every scale)
or `I2cClock::csi` (4 MHz, which `init()` starts).

The chooser refuses a speed below ES0565 2.14.1's floor (4 / 10 / 20 MHz)
or 53.4.3's two conditions, and one whose fields do not fit: at 250 MHz
Sm's setup condition wants tr(max) + tSU;DAT(min) = 1250 ns of tSCLDEL,
and the field holds 16 x 16 kernel periods, 1024 ns. A bus that states its
rise time (`I2cBusTiming`) gets Sm there.

Unmeasured, the chooser charges tSYNC1 + tSYNC2 its floor (two kernel
periods and tAF(min) an edge) and the requested rate is a ceiling. On the
bench pair (1.5 kOhm, two boards, flying wires) the period measured on the
pad (letter c) runs 23 to 34 core cycles over that floor on the HSI and
the PCLK - about 90 to 140 ns of the edges' slopes - so the HSI's three
rungs run at 97.5, 377 and 865 kHz.

## The pads

Open drain with no pull, at `I2cPins::speed` (medium by default, the class
for flying wires). With the 1.5 kOhm pull-ups of the bench pair the low
level sinks 2.2 mA; the edges measured under letter c imply a bus far
under the 67 pF at which 1.5 kOhm would miss Fm+'s 120 ns rise, and the
255-byte tenures of letter g are exact at Fm+ with and without the FMP
drive.

## How to use it

### A long write on the engines

A page of an EEPROM written while the core does other work (an excerpt,
`Bus` and `Arb` as in the smallest use but with engines, `page` a static
buffer lent until the reply):

```cpp
using Bus = brio::I2cHost<1, bus_pins, brio::DmaTxEngine<1, 0>, brio::DmaRxEngine<1, 1>>;

extern "C" void GPDMA1_Channel0_IRQHandler() {
    if (Bus::dma_isr()) { brio::post<Arb>(brio::TransferDone{Bus::status()}); }
}
extern "C" void GPDMA1_Channel1_IRQHandler() {
    if (Bus::dma_isr()) { brio::post<Arb>(brio::TransferDone{Bus::status()}); }
}

brio::post<Arb>(Bus::Request{
    .addr = 0x50,
    .tx = brio::lend<brio::Lease::reply>(static_cast<const uint8_t*>(page)), .tx_len = 65,
    .rx = {}, .rx_len = 0,
    .reply = brio::reply_to<Device, brio::I2cDone>(),
    .speed = brio::I2cSpeed::fast_plus_1m,
    .engine = brio::I2cEngine::dma,
});
```

The channels' vectors fire only on a transfer error; the tenure ends on
the I2C's STOPF entry, one interrupt for the 65 bytes.

### A polled target

The target role is the application's protocol; the client gives the
flags and the verbs. A loop that takes what a controller writes and
answers what it reads (an excerpt, `Target` an `I2cClient<1, bus_pins>`,
`handle()` and `next()` the program's):

```cpp
if (!Target::init(clock, {.own = 0x2C}, brio::I2cSpeed::fast_400k)) { ... }
for (;;) {
    if (Target::addressed()) {
        if (Target::host_reads()) { Target::flush(); }   // yesterday's byte out of TXDR
        Target::answer_address();                        // releases SCL
    } else if (Target::data_ready()) {
        handle(Target::take());
    } else if (Target::data_wanted()) {
        Target::give(next());
    } else if (Target::host_nacked()) {
        Target::clear_nack();
        Target::flush();      // the byte asked for after the last one never leaves
    } else if (Target::stop_seen()) {
        Target::clear_stop();
    }
}
```

## Bench findings

The suite `test_stm32h5_i2c` on both boards of the pair, each in turn the
host with the other running `twi_peer`; `z` the letters one board judges
alone, `y` the peer letters; the final image green ten times in each set on
each board (forty runs, 19 and 33 verdicts). Figures cover both boards.

- **The registers** (a): 53.9's reset values on I2C1..I2C4; the three new
  CR1 bits read back; TIMINGR, DNF and ANFOFF writes under PE ignored.
- **The refusals** (b, r): the sixteen reserved addresses answered
  `i2c_rejected` with no START, against a target acknowledging every
  address and the general call, which saw one match - the legal one after
  them; `dma` on an engineless host refused; on the CSI only Sm, on the
  PCLK at 250 MHz no Sm.
- **The timing on the wire** (c): SCL's period, measured on the pad,
  between the arithmetic's floor and the derived ceiling at the three
  speeds on the HSI (2561 to 2573, 663 to 664 and 288 to 290 core cycles: 97.5,
  377 and 865 kHz), Fm and Fm+ on the PCLK (657 to 659 and 281 to 283) and Sm
  on the CSI (2610 to 2624, the CSI's synchronization a quarter of a
  microsecond an edge).
- **The address NACK** (d): every shape on I2C1 and I2C4, interrupt and
  dma, ends `i2c_nack_addr` in one interrupt, TXDR empty and no channel
  claimed after.
- **Integrity** (q): I2C1 and I2C4 hosts, interrupt and dma, against I2C1
  and I2C4 clients, a write of 16, a read of 16 and a write of 2 then a read
  of 16, at Sm, Fm and Fm+: thirty actions, ninety tenures, exact at both
  ends, one repeated START each.
- **NACKs** (n): a byte refused mid-write ends `i2c_nack_data`, the
  transmit channel given back for the next tenure.
- **Stretching** (s): a target holding 400 us a byte: a write of eight takes
  3253 to 3256 us (eight holds), a read 3654 to 3657 us (nine), every byte
  intact on both mechanisms.
- **10-bit addressing** (t): a write, a read with the complete header and a
  write-then-read with HEAD10R, exact; ADDCODE reads 0x7A for 0x2C5; a
  header nobody answers ends at one NACK and one STOP.
- **The rates with a target** (g): 255-byte writes exact, the period 2561
  to 2570, 662 to 664 and 288 to 289 core cycles at the three rungs - the
  address phase's own, so the target stretched nothing - with and without
  the FMP drive at Fm+.
- **The automatic clears** (u): as "What the silicon does" says.
- **ES0565 2.14.1** (e): staged with this host's setup time forced to 125
  ns and to 94 ns into a target on the CSI's 4 MHz (250 ns a period): no
  fault in 64 bytes at either; the controls (the same words into a 32 MHz
  target, the host's own word into the 4 MHz one) exact.
- **This board's client** (w): written and read by the peer's host, exact.
- **The wake from Stop** (x): this board's client (I2C1 on the HSI) armed,
  the device in Stop at SVOS3 with the tick paused; the peer's host
  addressing it 20 ms after this board's probe wakes it - STOPF set, ADDR
  already standing at the wake, one interrupt - and its eight bytes arrive
  whole once the clock is back, the peer's host answered `i2c_ok`.
- **Under contention** (j, item 7b): ten 255-byte writes and ten 255-byte
  reads at Fm+ on the engines with twelve copy engines running back to back
  on the other channels: every byte at both ends, `i2c_ok`, one interrupt a
  tenure, no receive channel late at STOPF.

## Not covered yet

Driver gaps:

- **10-bit addressing in the host's Request**: the shared Request's address
  is seven bits on every family; changing that is a decision for every
  stratum (the resource and the client carry 10-bit addressing).
- **The general call from the host**: refused with the reserved range by
  every host until it is a feature of its own (design/i2c-bus.md).
- **Transfers past 255 bytes in the host** (RELOAD): the Request's lengths
  are a byte.
- **The SMBus as a protocol** (PEC phases in the Request, ARP, the alert's
  handling): no SMBus device on the bench; born with the first.
- **The PLL's R output as kernel clock**: the clock task runs neither PLL2
  nor PLL3.
- **The client on the GPDMA as a task**: the client is polled; a program
  moves a target's data on the GPDMA through the resource (letter u does).
- **The H503 and the H5Ex/H5Fx** are refused by name (manuals not read);
  the pads of packages other than the LQFP64 and LQFP100 are checked for
  bonding by the port alone.

Implemented, not bench-verified:

- I2C2 and I2C3 (compiled on every header; no pad of theirs is wired).
- The SMBus time-outs, the PEC and the alert on the wire, and ES0565
  2.14.3's sequence: an SMBus partner, or a peer arming them, would.
- The digital filter and the analog filter off on the wire; the general
  call and OAR2's narrower masks on the client (letter r runs the widest).
- Arbitration lost (`i2c_arb_lost`) and a bus error in a tenure: a second
  controller racing this one would.
- `settle_late_read()`: a receive channel late at STOPF behind channels of
  higher priority; letter j's copies run below it.
- The per-bus timeout's two cases on this host (design/i2c-bus.md's table: a
  client holding SCL, a START into a held SDA): a peer holding a line would
  measure them; this family's peer does not serve `hold_sda`.
- `rebase()` under a dynamic clock (this stratum has no DynamicClock).
