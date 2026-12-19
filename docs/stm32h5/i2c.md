# I2C (STM32H5)

This document is for a programmer who needs devices on an I2C bus - a
sensor, an EEPROM, a converter, several of them sharing two wires through
the bus arbiter ([design/i2c-bus.md](../design/i2c-bus.md) is the model) -
or this chip answering on such a bus as a target. The STM32H5's I2C counts
the bytes of a transfer and sends the STOP itself, so a tenure (the bus
held from one START to the STOP that ends it) of N data bytes costs N
interrupts when the core moves the bytes (N - 1 for the bytes, one at the
STOP), one more for the repeated START of a write followed by a read, and
one or two in all when the GPDMA moves them. `brio/stm32h5/i2c.hpp` holds
it in three layers: `I2c<n>`, the instance, one verb per register fact;
`I2cHost<n, pins, TxEngine, RxEngine>`, the host task `util/i2c_bus.hpp`
drives, whose Request carries every family's fields by name; and
`I2cClient<n, pins>`, the target. I3C (RM0481 ch. 54) is another block and
not driven here.

Three words recur. A tenure has a write half, a read half or both (a
write, then a read behind a repeated START). The host moves a half's data
bytes by one of two mechanisms, which the program names per request: the
interrupt (the pump: one entry of the event vector per byte), or two GPDMA
channels, the engines (`DmaTxEngine` and `DmaRxEngine` from
[stm32h5/dma.hpp](dma.md), named as the host's last two template
arguments). And a "letter" is one test of the suite `test_stm32h5_i2c`,
whose results are in "Bench findings".

The smallest use, a register read behind the arbiter (an excerpt: `P` is
the platform, `clock` the board's clock tag after its `init()`, `Device`
the requester's active object; the `post` of the request runs in one of
`Device`'s handlers, and `reg` and `value` are static because they are lent
until the reply):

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

`I2cBus`'s arguments are the host, the platform, the depth of its queue of
pending requests (4), the policy around each tenure (`BusPassThrough`: none)
and the per-bus timeout (20 ms); [design/i2c-bus.md](../design/i2c-bus.md)
describes each. The register index goes out, a repeated START turns the bus
round and the value comes back in one tenure, two interrupts in all (the
transfer complete that turns it round, the STOP that ends it); `Device`
receives an `I2cDone` whose status is `i2c_ok`, `i2c_nack_addr`,
`i2c_nack_data`, `i2c_arb_lost`, `i2c_rejected`, `i2c_bus_busy`,
`i2c_line_held` or `i2c_timeout`.

What decides correctness even there:

- **The kernel clock and the speed.** The rate divides the instance's
  kernel clock, not the core's. The default kernel is the HSI after its
  divider HSIDIV: 32 MHz under every clock task (the board's `Clock`
  configuration) except one that runs the core from the HSI itself
  (`ClockSource::hsi`), where HSIDIV gives the core's 64, 32, 16 or 8 MHz
  and the I2C shares it - all three speeds at 64 and 32 MHz, Sm and Fm at
  16, Sm alone at 8. A Request's `speed` is Sm (100 kHz) unless it names
  another, so `init()` refuses a kernel clock that cannot make Sm: the
  250 MHz PCLK against the standard's worst rise time (the setup delay's
  four bits run out, "The kernel clock"), unless `init()` is told the
  bus's edges. A faster speed the kernel cannot make (Fm and Fm+ on the
  CSI's 4 MHz) is refused per request, `i2c_rejected` with nothing on the
  wire; `speed_ok()` says which. PLL3's R output (PLL2's on the H543/H553)
  is a kernel only where the program's `Clock` type runs it: the kernel is
  `init()`'s run-time argument, so a PLL output the type does not run is
  `init()`'s false, not a compile error.
- **Two vectors.** Each instance has an event line and an error line, and
  both bodies must be bound: a lost arbitration arrives on the error line
  alone.
- **The pads**, named with the AF DS14258's tables give the signal there.
  On the STM32H562 and H563 the AF is checked against those tables, on
  the STM32H523 against DS14540's tables 14 and 15, so a wrong
  one does not compile; on other parts the AF is not checked and the
  program is trusted. Whether the pin is bonded is checked by pin on the
  LQFP48, LQFP64 and LQFP100 and by port on other packages. The pads are
  configured open drain with no pull; the pull-ups are the board's.
- **The buffers are lent** until `I2cDone` arrives, and a bus with no
  timeout can be stopped for good by a device that holds a line during a
  tenure ([design/i2c-bus.md](../design/i2c-bus.md), "The per-bus timeout").
- **A wire that is not free is answered at once.** `start()` reads BUSY
  and both pads before it writes the START. BUSY standing is watched for
  at least 100 us, twenty half bits of standard mode, as a count of polls at
  the core rate with no timer read - under a `DynamicClock`, the faster of the
  rate of the last commit and the HSI's, so a crystal's fall under the watch
  never shortens it (RM0481 11.4.10: the fall lands on the HSI, or on the CSI,
  which is slower, as STOPWUCK selects): falling in it - this host's own
  STOP landing after a transfer error ended a tenure before STOPF, or another
  tenure's STOP - lets the START go; the lines moving or one held low in it -
  another controller's tenure, or a held SDA that fell under a high SCL,
  which the block takes for a START - answer `i2c_bus_busy`; the lines still
  and high for all of it - a BUSY no tenure explains, which a synchronous
  answer would otherwise leave for ever - take a PE cycle in place (counted
  in `unwedges()`) and the START goes; BUSY clear with a
  line low - a held line after `recover()`'s PE cycle, which clears BUSY -
  is answered `i2c_line_held`. Nothing goes on the wire and nothing needs
  recovering: on `i2c_bus_busy` the request may be posted again, and on
  `i2c_line_held` freeing the wire is the program's (`unstick()`, or the
  client's power) before the next request
  ([design/i2c-bus.md](../design/i2c-bus.md), "A wire that is not free").
- **SysTick running, for `unstick()`**: the half bit of its pulses is a wait
  on that counter, so the program starts its ticker (or a `SysTickCounter`)
  first. Without it the answer is `i2c_unstick_untimed` and nothing is done.

## Documents of record

| Document | What is used |
|---|---|
| RM0481 Rev 6, ch. 53 (I2C) | 53.3 table 578 (the four instances); 53.4.3 (the kernel clock's conditions); 53.4.5 (the filters, the setup and hold inequalities, tables 581 and 582); 53.4.6 (the PE reset); 53.4.7 (the stretches, the byte counter, table 583); 53.4.8 (the target, NOSTRETCH, byte control); 53.4.9 (the controller, tSCL, table 584, the 10-bit sequences); 53.4.10 (tables 585 and 586); 53.4.11..53.4.13 (SMBus, tables 588..591); 53.4.16 (the wake from Stop); 53.4.17 (the errors); 53.5..53.7 (low power, table 593's two lines, DMA); 53.9 (the registers) |
| RM0481 Rev 6, ch. 10, 11, 14, 16 and 18 | 10.8.5 and table 108 (what wakes a Stop at which scale, [pwr.md](pwr.md)); 11.8.29 and 11.8.32 (the gates), 11.8.43 (RCC_CCIPR4, I2CnSEL); 14.5.9 (SBS_PMCR's PBx_FMP); the GPDMA and table 142's requests ([dma.md](dma.md)); table 157's wake-up lines ([exti.md](exti.md)) |
| DS14258 Rev 6 | tables 15 and 16 (the alternate functions, 38 I2C cells extracted into `brio/stm32h5/device_tables.hpp`); the pin table's FT_f structures; table 21 (the kernel clock's ceiling); tables 45 and 46 (the HSI's and the CSI's accuracy); table 59 (a pad's VOL, with and without the Fm+ drive); 5.3.33 and table 111 (tAF, 50 to 160 ns) |
| ES0565 Rev 9 | 2.14.1 (the setup-time sampling fault, its 4 / 10 / 20 MHz floor), 2.14.2 (a spurious bus error in controller mode), 2.14.3 (SDA held after an SMBus time-out in target mode) |
| DS14540 Rev 3, ES0621 Rev 3 | the STM32H523 (ES0621 the H523/H533's): tables 14 and 15 (18 I2C cells extracted beside DS14258's) and the pin table's structures (FT_f on most I2C pads, FT_h on PB3, PB4 and PB12, FT_sh on PD6 and PD7); ES0621 2.13.1 to 2.13.3 are ES0565's 2.14.1 to 2.14.3 |
| ST's HAL v1.7.0, `stm32h5xx_hal_i2c.c` | read as the oracle of shape and cost, never copied ("The engine against the chapter") |

## What the silicon does

- **Four instances of one design** (table 578: every feature in every
  column): I2C1 and I2C2 on every part, I2C3 on every part but the H503
  (the H523/H533, H543/H553, H562/H563/H573 and H5Ex/H5Fx headers declare
  it), I2C4 on the H562/H563/H573 and the H5Ex/H5Fx. Each has an event line (RXNE, TXIS,
  STOPF, TC, TCR, ADDR, NACKF) and an error line (BERR, ARLO, OVR, PECERR,
  TIMEOUT, ALERT), table 593.
- **The register file is the STM32G0's I2C plus three bits of I2C_CR1**:
  STOPFACLR (31), ADDRACLR (30) and FMP (24). Every other field of the ten
  registers has the same position and meaning, the device headers' I2C
  macros differing in those three alone. An IP stratum is factored only
  where two families' register descriptions are identical, so this driver
  is the STM32H5's own.
- **Out of reset** every register reads 53.9's values (ISR 0x1, TXE alone),
  and the three new bits take a write and read back (letter a).
- **PE protects what 53.4.5 says it does**: a TIMINGR write and a DNF and
  ANFOFF write under PE are ignored by the silicon (letter a reads TIMINGR
  and CR1 back unchanged); the resource refuses them before they reach it.
- **The byte counter frames the tenure** (53.4.7). NBYTES with AUTOEND
  sends the STOP itself; AUTOEND clear raises TC with SCL stretched, and a
  START set there is the repeated START (53.9.2). Under AUTOEND a NACK
  makes the controller send the STOP by itself.
- **The stretches** (53.4.7, either role). A receiver stretches SCL when a
  byte completes while RXNE still stands; a transmitter when TXDR is empty
  after the acknowledge. A target that answers slowly therefore holds the
  bus wherever it has not yet read or written: letter s's target waits
  400 us at the address match and before each byte; in a write of eight
  the next byte shifts in under each wait and the eighth arrives into an
  empty RXDR, so the eighth wait falls after the STOP (eight holds), and in
  a read the eighth byte shifts out under a ninth wait (nine holds).
- **A 10-bit header nobody acknowledges ends at one NACK and its STOP**, as
  a 7-bit address does (letter t). 53.4.9 says the controller "keeps
  resending the target address in a loop until the first address byte ...
  is acknowledged"; on the bench silicon (revision X, both dies) it does
  not.
- **The two automatic clears** (53.9.1) are target-mode features.
  ADDRACLR: the address match never stands and stretches nothing, so a
  target with one address can move its data on the GPDMA with no CPU
  action (letter u: two writes land whole with no flag touched; without it
  the match holds SCL until the target lets go). Its price: the matched
  address and the direction can no longer be read at ADDR, and 53.9.1
  gives it to a target that "enables only one target address" - no second
  address, no general call, the program's duty. STOPFACLR: a NOSTRETCH
  target that leaves STOPF to the hardware gets no OVR on the next
  tenure's first transmitted byte. Without it OVR rises on that byte
  (53.4.8), yet the byte loaded in TXDR goes out (53.4.17: TXDR's content
  is sent when TXE is clear, 0xFF when it is set); letter u reads the
  bytes at the controller, exact both ways. Its price: the end of a tenure
  no handler sees.
- **The Fm+ drive is the instance's** (I2C_CR1.FMP). SBS_PMCR's
  PB6_FMP..PB9_FMP are for a pad "not used by I2C peripheral ... to drive a
  LED" (14.5.9). Every SCL and SDA cell of DS14258's tables sits on an FT_f
  pad, so every pad an I2C can take has the 20 mA drive. DS14540's do
  not: on the STM32H523, PB3 (I2C2's SDA), PB4 (I2C3's SDA) and PB12
  (I2C2's SDA) are FT_h and PD6 and PD7 FT_sh, pads with no Fm+ drive, so
  a host's `fast_plus_drive(true)` leaves FMP clear when its SCL or SDA
  is one of them (`fast_plus_drive_offered`, false there); the resource's
  `I2cConfig::fast_plus` knows no pads and stays the program's word. Table 59 holds a
  pad's VOL at 0.4 V up to 8 mA from 2.7 V, and an FT_f pad's with the
  drive up to 20 mA, so a bus needs FMP when its pull-ups draw more than
  8 mA at 0.4 V: under about 360 Ohm at 3.3 V, the pull-ups a heavily
  loaded bus needs to meet Fm+'s 120 ns rise. The bench pair's 1.5 kOhm
  draw 1.93 mA, and letter g runs Fm+ at the same period with and without
  it.
- **Wake from Stop** needs the HSI or the CSI as the kernel clock (a PLL
  output stops in Stop with every PLL, RM0481 11.4.9), DNF 0
  (53.9.1's note: WUPEN can be set only with DNF = 0000; the resource
  refuses it otherwise, letter b) and stretching (53.4.16), and a Stop at
  SVOS3: table 108 gives the I2C no wake at SVOS4 or SVOS5 ([pwr.md](pwr.md),
  "What wakes a Stop"). The wake-up lines are the EXTI's direct lines 21,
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
| FMP | offered (`fast_plus_drive()`) | the program's to raise for a Fm+ bus whose pull-ups draw more than a normal pad sinks (above); not gated by PE. SBS's PBx_FMP are a GPIO's (14.5.9) and not written |
| The DMA requests (table 142) | used | two engines on any GPDMA channels, both at `low_weight_high` (a starved channel stretches SCL over every byte but a read's last, which the STOPF entry settles: [design/dma.md](../design/dma.md)), armed for their errors alone: a tenure costs the I2C's interrupts and no GPDMA one |
| The kernel-clock multiplexer | the PCLK, the HSI, the CSI, PLL3's R (PLL2's R on the H543/H553) | - |
| The analog and digital filters | offered (`I2cFilters`) | both enter the timing arithmetic |
| NOSTRETCH, SBC, OAR2's masks, the general call | the client's and the resource's | target features; the host's Request refuses address 0x00 with the reserved range |
| 10-bit addressing (ADD10, HEAD10R, OA1MODE) | the resource's and the client's | the shared Request's address is seven bits on every family (design/i2c-bus.md); letter t runs the three 10-bit sequences on the resource against a 10-bit client |
| PEC, the SMBus addresses, the alert, the three time-outs | the resource's | no SMBus device on the bench; `timeouts()`, `pec_byte()`, `pec()` and `I2cConfig`'s bits, with the time-out arithmetic pinned against tables 589..591 |
| The wake from Stop (WUPEN) | the client's (`wake_from_stop()`) | checked against its three conditions; the Stop's scale is the program's |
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
`release()`. These are plain register accesses for setup, or for the one
task that owns the instance; none masks interrupts, and only `disable()`
and `cycle()` wait (for PE to read back, bounded).

`I2cPins` names `scl`, `sda` and, for the SMBus alert, `smba` (each a
`PinSel`, [port.md](port.md)), and `speed`, the slew class of the pads,
medium by default. `i2c_pins_valid(n, p)` checks each named pad's bonding
and, on the H562/H563, DS14258's cell for the signal, on the H523
DS14540's (I2C3's SDA on PB4 at AF9 is a cell of the latter alone).

`I2cHost<n, pins, TxEngine = NoDmaEngine, RxEngine = NoDmaEngine>`:

- `Request` - `addr`, `tx`, `tx_len`, `rx`, `rx_len`, `reply`, `speed` (Sm
  by default), `engine` (the interrupt by default); 28 bytes.
- `init(clock, kernel = I2cClock::hsi, filters = {}, bus = {})` - main
  context, after the clock task. `bus` states the bus's edges
  (`I2cBusTiming`: `rise_ns`, `fall_ns`, `setup_ns`, `sync_ns`), one
  statement for the three speeds; left out, each speed is solved against
  the standard's worst figures. False when Sm cannot be made, the kernel
  code is not offered, the `Clock` type does not run the PLL output the
  code names, or the CSI does not start.
- `start(r)` - the arbiter's call. False when the wire moves (the vectors
  end the tenure). True when the request is already finished and
  `status()` holds the answer: `i2c_rejected` for a speed the kernel cannot
  make, an address outside 0x08..0x77 or `dma` with no engines;
  `i2c_bus_busy` for BUSY standing past its 100 us watch with a tenure on the
  wire and `i2c_line_held` for a pad read low with BUSY clear, both before
  anything is written (two loads: ISR and the
  pads' IDR, one register when the pads share a port); and `i2c_bus_error`
  for a START left standing by a program's own use of the resource.
- `lines_high()` - both pads read high, from any context.
- `isr()`, `error_isr()`, `dma_isr()` - the bodies of the event line, the
  error line and the channels; each true on the tenure's end, which
  `dma_isr()` never is: a channel's transfer error ends the tenure on the
  wire, and its completion is the STOPF entry's (below).
- `status()`, `speed_ok(s)`, `scl_hz(s)`, `timing_of(s)`, `kernel_hz()`,
  `reference_hz()` (the core rate last given), `fast_plus_drive()`,
  `idle()`, `spurious_bus_errors()` (ES0565 2.14.2's flags swept),
  `late_reads()` (reads whose receive channel was still running at the
  STOP), `claim_smba_pad()`, `commit(hz)`, `unstick()`, `recover()`,
  `release()`, `has_dma`.

A bus that states its edges, for the 250 MHz PCLK (the figures the suite
gives the bench pair, whose rise letter c bounds at 85 ns; setup is Sm's
250 ns because one statement serves the three speeds):

```cpp
if (!Bus::init(clock, brio::I2cClock::pclk, {},
               brio::I2cBusTiming{.rise_ns = 100, .fall_ns = 120, .setup_ns = 250, .sync_ns = 0})) { ... }
```

`I2cClient<n, pins>`: `init(clock, I2cAddressConfig, speed, kernel,
filters, no_stretch)` (`speed` is the fastest bus the target expects: it
sets the hold and setup delays, SDADEL and SCLDEL, not a clock rate);
`general_call()`, `byte_control()`, `auto_clear()`; `addressed()`,
`host_reads()`, `matched_address()`, `answer_address()`, `data_ready()`,
`take()`, `data_wanted()`, `give()`, `flush()`, `answer_byte()`,
`stop_seen()`, `clear_stop()`, `host_nacked()`, `clear_nack()`,
`overrun()`, `clear_overrun()`, `flags()`, `clear()`;
`smbus_timeout_release()` (ES0565 2.14.3's sequence); `wake_from_stop()`;
`isr()`, `error_isr()` (each the pending flags as a word, not the host's
"tenure ended"), `interrupt()`, `kernel_hz()`, `release()`.

The timing arithmetic is free functions: `i2c_timing_for(kernel_hz, speed,
filters, bus)` solves 53.4.5's conditions for a register value (nullopt
when the kernel cannot make the speed), `i2c_scl_hz()` prices one,
`i2c_setup_ok()`, `i2c_hold_ok()`, `i2c_hold_upper_ok()` judge a
hand-written word, `i2c_timeout_code_for()` and `i2c_timeout_us()` are the
SMBus time-outs both ways.

## The engine against the chapter

**The pump**, read in the release disassembly: the event entry loads CR1
and ISR once, masks the flags by the enables and tests the phase (eleven
instructions); from the flag tests a received byte is 15 instructions (the
byte stored, the position advanced, RXIE taken down at the second-to-last)
and a transmitted one 20, every field one offset from one base register,
no call. The STOPF entry settles the last byte, reads NACKF, writes the
idle enables in one store, sweeps the flags and flushes TXDR when a
refused byte stands there.

**What it costs the core** (letter k, measured as the cycles a tenure
steals from a calibrated main loop, so every entry and exit counts, at a
steady speed and with the tick paused; [benchmark.md](../design/benchmark.md)
describes the instrument). The glue in these figures is the suite's: its
dispatch to the live host and an entry count, eleven instructions an
entry, where a program's glue posts `TransferDone` instead. b is the pump's
cost of a byte, F what a half costs beyond its N - 1 byte entries
(`start()` and the STOPF entry), E the engines' whole cost; the range is
twenty runs, ten with each board as the host, at Sm, Fm and Fm+ alike but
for a write's F and short E at Sm, a dozen cycles and two cycles higher:

| | b | F | E, 2 bytes | E, 32 bytes |
|---|---|---|---|---|
| write | 90 to 91 | 340 to 343 (Sm: 352 to 354) | 378 to 379 (Sm: 380 to 381) | 388 to 390 |
| read | 82 | 324 to 328 | 370 to 371 | 400 to 401 |

With design/i2c-bus.md's inequality E - F <= (N - 1) x b - the pump
taking no entry for a write's first byte nor a read's last - the engines
cost the core less from two bytes written (the shortest write they carry:
a write of one starts no channel) and from two read, at every speed in
every run. A request at another speed than the last costs `start()` a PE
cycle and a TIMINGR store more, which these figures leave out. A byte
leaves the pump eight bus periods of slack before SCL would stretch
(53.4.7), 2000 core cycles at Fm+ against b's hundred, so with no other
interrupt between its entries the pump never stretches the clock (letter k
judges b against the slack at each speed). The 32-byte tenures' wall times
agree with it: on the pump as long as on the engines within 104
cycles at Fm+ and 302 at Sm, a difference the HSI's rate wandering
between two tenures can make and no table bounds.

**One interrupt a half on the engines.** Both channels are armed for
their errors alone; the STOPF entry asks the receive channel one load
(CxCR.EN, which falls when the block is in memory). A write ends in one
interrupt, a read in one, a write-then-read in two (TC, STOPF): letter q
counts them on every tenure, letter j counts the first two under twelve
copy engines. A receive channel still running at STOPF is waited for,
bounded: the byte still standing in RXDR is read by hand, or the tenure
answers `i2c_dma_fault` when the channel stays starved past the bound,
never a short buffer under `i2c_ok`.

**A transfer error ends the tenure on the wire.** A channel the GPDMA
stops on a bus error (16.4.17) leaves the controller where it found it:
a write stretching SCL on an empty TXDR, or a read receiving on with no
channel to empty RXDR (53.4.7). The channels' body (`dma_isr()`) resets
the channels, drops the DMA enables and the pump's interrupts in one
store, lets the requester's buffers go, and ends the tenure on the wire;
it completes `i2c_dma_fault` at its STOPF entry. Measured: a write so cut
ends with STOP alone, the peer seeing the preloaded byte and the STOP;
a read is not ended by STOP alone while its byte counter still counts -
STOP with one byte read away left SCL and SDA low, BUSY and RXNE set.
Read, not yet measured (letter l measures it): a read is ended by moving
its count to the next byte - NBYTES 1, AUTOEND and STOP in one CR2
store, the vendor library's own abort - and reading a standing RXDR byte
away, so that the byte in the shifter completes as the last, NACKed and
followed by the STOP (53.9.2), wherever in the read the error fell; the
receive interrupt stays up until STOPF and reads away every byte that
lands after, so that none stretches SCL however late the channels'
vector came. A
receive channel that fails on the read's last beat can lose the race to
STOPF (the controller has already NACKed and stopped by AUTOEND), so the
STOPF entry also reads the receive channel's error flag, one load,
before it trusts EN's fall.

**The vendor's library**, read before this engine was written:
`HAL_I2C_Master_Transmit_IT` arms NACKIE and loads no byte before the
START, so a write of N takes N + 1 entries and a NACK one of its own; its
`I2C_Master_ISR_IT` reads ISR and CR1 through a function pointer behind a
lock. Its DMA path ends a transfer in two interrupts, the channel's
completion and then STOPF. Here a write of N takes N entries on the pump
and one on the engines.

**The address NACK** is named at STOPF from two facts: TXE clear (a byte
still stands in TXDR) and no TXIS served - no byte past the preloaded first
taken by the pump, or under `dma` the transmit channel's source count
(`source_left()`) still at its length, its first read gated by the request
(RM0481 16.4.11).

## The kernel clock

`init()` takes the kernel: `I2cClock::hsi` (the default: the HSI through
HSIDIV, 32 MHz unless the core runs from the HSI, "What decides correctness"
above; the bus rate stays put when the core's moves, and it is a clock the
wake from Stop takes), `I2cClock::pclk` (APB1's for I2C1 and I2C2, APB3's
for I2C3 and I2C4: 4 ns of resolution at 250 MHz, within DS14258 table 21's
ceiling at every scale), `I2cClock::csi` (4 MHz, which `init()` starts) or
`I2cClock::pll3_r` (code 01: PLL3's R output, or PLL2's R on the H543/H553
under the name `i2c_pll2_r<>`, which exists there alone
(`neg/i2c_pll2_r_absent.cpp`), at the rate the
program's `Clock` type names for it in `PllOutputs`, [clock.md](clock.md)).
A CSI that `init()` started comes back after a Stop with the sleep site's
`resume_clock()`, the I2C answering with no new `init()` (`test_stm32h5_pll`
letter g); a plain `SysClock::init()` later turns it off unless the type
uses it, and asks for every driver to be set up again. The PLL output is
checked at
`init()`, which answers false where the type does not run it, and its rate
is read from the type there, so `commit()` keeps it; table 21 gives the
I2C the PLL's own ceiling at every scale, which the type already
enforces. The pair runs PLL3's R at 50 MHz: the three speeds at the
arithmetic's floor plus the 29 to 33 cycles the bus adds, as on the PCLK
(one crystal's clocks; letter c), and every byte both ways on both
instances and both engines at Sm and Fm (letter v).

The chooser refuses a speed below ES0565 2.14.1's floor (4 / 10 / 20 MHz)
or 53.4.3's two conditions, and one whose fields do not fit: at 250 MHz
Sm's setup condition wants tr(max) + tSU;DAT(min) = 1250 ns of tSCLDEL,
and the field holds 16 x 16 kernel periods, 1024 ns - so with the
standard's figures the PCLK makes Sm only up to 204.8 MHz. A bus that
states its rise time gets Sm there, as the pair's does (letter b). The
erratum's floor stays a refusal although letter e did not reproduce the
fault: a fault not reproduced on two boards proves nothing about the
erratum's population.

Unmeasured, the chooser charges tSYNC1 + tSYNC2 its floor (two kernel
periods and tAF(min) an edge, tAF(min) in whole kernel periods rounded
down) and the requested rate is a ceiling. On the bench pair (1.5 kOhm,
two boards, flying wires) the period measured on the pad (letter c) runs
27 to 30 core cycles (108 to 120 ns) over a floor that charges tAF(min)
exactly, on the PCLK, whose rate is the core's own: the edges' slopes, the filters'
delay past tAF(min) and the synchronization's spare kernel period
together. Charged whole to SCL's rise to VIH (1.2 x R x C from 0 V), that
bounds the bus at 67 pF; the standard's tr (30 % to 70 %, 0.85 x R
x C) is then at most 85 ns, within Fm+'s 120 ns, which 1.5 kOhm would miss
only above 94 pF. On the HSI the same excess sits inside the HSI's 1.6 %
(DS14258 table 45 over -20..105 C and the supply, [clock.md](clock.md)'s
table), so the HSI's three speeds run at about 97, 377 and 866 kHz without
the bus being read off them.

**Under a dynamic clock.** The host and the client a `DynamicClock`
drives are among its listed users, or their `init()` does not compile
(the client's refusal: `neg/i2c_client_not_listed_by_the_dynamic_clock.cpp`). On the HSI, the CSI or PLL3's R the kernel does not
move - the pack holds the HSI's divider and PLL3 still
([clock.md](clock.md)) - so at a switch nothing is written and no PE
cycle runs: the host records the core rate its time-outs count in, the
client nothing (the unstick's half bit is a wait on the clock itself, read
when it runs). On the bus clock the kernel is the core's rate:

- the host answers busy to `prepare()` while a tenure is in flight, and
  at the commit solves the three speeds' TIMINGR again for the new rate
  and writes the one in force, a PE cycle on an idle bus (53.9.5:
  TIMINGR takes a write only with PE clear); a speed the new rate cannot
  make is marked unreachable (`speed_ok()`) and refused per request;
- the client answers `cannot` where the new rate has no TIMINGR for its
  speed, and busy while it holds an event unread or a byte to send
  waiting under NOSTRETCH; at the commit it writes TIMINGR within a PE
  cycle, which clears no configuration register (53.4.6) and keeps the
  NACK the program had asked for. A controller that addresses the client
  during the cycle's few bus cycles is not acknowledged.

A host or a client that does not hold its instance (never brought up,
released, or a host on an instance configured as a target) answers ready
and is left alone.

## The pads

Open drain with no pull, at `I2cPins::speed` (medium by default, the class
for flying wires). With the 1.5 kOhm pull-ups of the bench pair the low
level sinks 1.93 mA at 0.4 V; the bus is at most 67 pF by letter c's
periods, and the 255-byte tenures of letter g run Fm+ exact at the same
period with and without the FMP drive.

## How to use it

### A long write on the engines

Sixty-four bytes written to a device while the core does other work (an
excerpt: `Bus` and `Arb` as in the smallest use but with engines, `block`
a static buffer of 65 bytes - a one-byte register address and the data -
lent until the reply). The I2C's two vectors from the smallest use stay
bound: the tenure ends on the STOPF entry. The cast makes the loan's type
`const uint8_t`, the type of the Request's `tx`. The bus is Fm+ without the
FMP drive, as on the bench pair; a bus with pull-ups under about 360 Ohm
raises it first (`Bus::fast_plus_drive(true)`).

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
    .tx = brio::lend<brio::Lease::reply>(static_cast<const uint8_t*>(block)), .tx_len = 65,
    .rx = {}, .rx_len = 0,
    .reply = brio::reply_to<Device, brio::I2cDone>(),
    .speed = brio::I2cSpeed::fast_plus_1m,
    .engine = brio::I2cEngine::dma,
});
```

`DmaTxEngine<1, 0>` is GPDMA1's channel 0, `DmaRxEngine<1, 1>` its channel
1 ([dma.md](dma.md)). The channels' vectors fire only on a transfer error;
the tenure ends on the I2C's STOPF entry, one interrupt for the 65 bytes.

### A polled target

The target role is the application's protocol; the client gives the
flags and the verbs. A loop that takes what a controller writes and
answers what it reads (an excerpt for a program with nothing else to do:
`Target` an `I2cClient<1, bus_pins>`, `handle()` and `next()` the
program's):

```cpp
if (!Target::init(clock, {.own = 0x2C}, brio::I2cSpeed::fast_400k)) { ... }
for (;;) {
    if (Target::addressed()) {
        if (Target::host_reads()) { Target::flush(); }   // a byte the last tenure left in TXDR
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

The figures down to "`unstick()` without SysTick" were measured with
`test_stm32h5_i2c` between two STM32H562 boards, each
in turn the host with the other running `twi_peer`; the last section is the
pair the two-board letters run on, an STM32H523CE and an STM32G0B1CB. The suite's keys: `z` the letters one
board judges alone (21 verdicts), `y` the letters that need the peer (35
with letter v), ten runs of each set with each board as the host, all
green, and with letter v and the clock type that runs PLL3's R, `v` and
`c` ten times, `z` and `y` once more with each board as the host, green.
The suite as it stands - `z` 25 verdicts, two of them skipped (I2C3,
below), `y` 58 - ran ten times more with each board as the host, all
green; the figures of letter d's I2C2 and of letters h, j, l and w below
are those runs'. Figures cover both STM32H562 boards.

- **The registers** (a): 53.9's reset values on I2C1..I2C4; the three new
  CR1 bits read back; TIMINGR, DNF and ANFOFF writes under PE ignored
  (TIMINGR reads 0x10420F13, CR1 0x1).
- **The refusals** (b, r): the sixteen reserved addresses answered
  `i2c_rejected` with no START; against a target acknowledging every
  address and the general call, that target counted one match: the legal
  address sent after the sixteen. `dma` on an engineless host refused; on
  the CSI only Sm; the 250 MHz PCLK refused by `init()` with the
  standard's edges and taken with the pair's stated bus, all three speeds
  offered.
- **The timing on the wire** (c): SCL's period, measured on the pad,
  between the arithmetic's floor and the derived ceiling (the HSI's 1.6 %
  over -20..105 C and the CSI's 5.6 % over 0..85 C in the bounds,
  [clock.md](clock.md)'s table): on the HSI 2561 to 2569, 661 to 665
  and 288 to 289 core cycles at Sm, Fm and Fm+ (about 97, 377 and 866
  kHz); on the PCLK with the stated bus 2528 to 2530, 661 to 663 and 283
  to 285, 27 to 30 cycles over the nominal floor, which bounds the bus at
  60 to 67 pF; on the CSI at Sm 2614 to 2624, 90 to 100 cycles (360 to
  400 ns) over its floor - about a quarter of a microsecond a period of
  the CSI's synchronization beyond the edges the PCLK shows; on PLL3's R
  at 50 MHz (ten runs more with each board as the host) 2554 to 2555, 664
  to 665 and 283 to 287 against floors of 2524, 634 and 254, 29 to 33
  cycles over the floor, as on the PCLK (one crystal's clocks), the bus at
  65 to 74 pF.
- **The hosts on PLL3's R** (v, ten times with each board as the host):
  I2C1 and I2C4, on the interrupt and on the GPDMA, against the peer's
  I2C1 and I2C4 at Sm and Fm, 16 actions and 48 tenures a run, every one
  exact at both ends; Fm+ printed, exact every run; the kernel field
  reads 01 and `kernel_hz()` the type's 50 MHz.
- **The address NACK** (d): every shape on I2C1 and I2C4, interrupt and
  dma, ends `i2c_nack_addr` in one interrupt, TXDR empty and no channel
  claimed after. I2C2 on PB10/PB12, up on the pads' own pull-ups, the same
  at Sm on the interrupt. I2C3 on PA8/PC9 is skipped on both STM32H562
  boards: PA8 reads low under the pad's pull-up and its pull-down alike,
  with the far board running or held in reset, so the letter finds the
  pads not both high and runs nothing there. On both STM32H562 boards PA8
  goes through 10 kOhm to the microSD socket's card-detect contacts, which
  here hold it to ground - stronger than the pad's 30..50 kOhm pull-up
  (DS14258 table 58); a pushed-pulled PA8, as the SPI letters' ready line,
  is not affected. These packages bond no other I2C3 SCL.
- **Integrity** (q): five host configurations (I2C1 and I2C4, each on the
  interrupt and on the engines, and I2C4's engined host on the interrupt)
  against I2C1 and I2C4 clients at Sm, Fm and Fm+ - thirty actions of
  three tenures each, a write of 16, a read of 16 and a write of 2 then a
  read of 16: exact at both ends, one repeated START each, and every tenure
  in the interrupts counted above (16, 16 and 18 on the pump; 1, 1 and 2 on
  the engines).
- **NACKs** (n): a byte refused mid-write by the peer's client under byte
  control (`byte_control()`, `answer_byte()`) ends `i2c_nack_data`, the
  transmit channel given back for the next tenure.
- **Stretching** (s): at Fm on the HSI, a target holding 400 us at the
  match and before each byte: a write of eight takes 3253 to 3256 us (eight
  holds and some twenty periods of the wire), a read 3654 to 3657 us (nine),
  every byte intact on both mechanisms.
- **10-bit addressing** (t): a write, a read with the complete header and a
  write-then-read with HEAD10R, exact; ADDCODE reads 0x7A for 0x2C5; a
  header nobody answers ends at one NACK and one STOP.
- **The rates with a target** (g): 255-byte writes exact, the period
  2561 to 2570, 662 to 664 and 288 to 289 core cycles at the three speeds - the same as the address phase's,
  so the target never stretched - and at Fm+ the same with and without the
  FMP drive on both ends.
- **The automatic clears** (u): as "What the silicon does" says; without
  ADDRACLR the first write stood 56.2 to 56.9 ms, until the target's deadline.
- **ES0565 2.14.1** (e): staged with this host's setup time forced to 125
  ns and to 94 ns into a target on the CSI's 4 MHz (250 ns a period): no
  fault in 64 bytes at either; the controls (the same words into a 32 MHz
  target, the host's own word into the 4 MHz one) exact.
- **This board's client** (w): written and read by the peer's host, exact,
  polled; driven from its two vectors (`isr()` on the event line,
  `error_isr()` on the error line) the same eight-byte write took 10
  event entries and the read 12, the error line armed and never
  entered.
- **The wake from Stop** (x): this board's client (I2C1 on the HSI) armed
  with `wake_from_stop()`, the device put in Stop at SVOS3 with the tick
  paused. The peer's host waits 20 ms from the rendezvous (an address-only
  tenure this board sends to nobody, which the peer sees as the bus going
  busy) and then writes eight bytes. Its address match wakes the device:
  PWR's Stop flag reads set (the device did stop), ADDR stands at the wake
  with SCL held, one interrupt. Once the clock is back the program answers
  the match and the eight bytes arrive whole in the same tenure; the peer's
  host answers `i2c_ok`.
- **Under contention** (j): ten 255-byte writes and ten 255-byte reads at
  Fm+ on the engines with twelve copy engines (GPDMA memory-to-memory
  blocks) running back to back on the other channels: every byte at both
  ends, `i2c_ok`, one interrupt a tenure, no receive channel late at STOPF.
  With the copies at `high`, above the receive channel and started once
  it has one byte left to read, 48 short reads (32 of one byte, 16 of
  four) came late at STOPF 48 of 48 in every run, and each ended `i2c_ok`
  with every byte the peer's, in one interrupt: the bounded wait at STOPF
  let the last byte land each time, and no read ended `i2c_dma_fault`.
- **A transfer error on the engines** (l): a write whose channel reads
  past the SRAMs ends `i2c_dma_fault` in 13868 to 13919 cycles and a read
  whose channel writes to the core's private bus in 19761 to 19851,
  against a bound of 52500 (the whole tenure's wire and 1000 cycles); the
  bus is released within a byte and the STOP (SCL and SDA high, BUSY
  clear), the peer sees one address match and one STOP in each
  direction, and the next tenure on the same engines runs exact with no
  `recover()`.
- **Held lines** (h, three runs with the STM32H562RGT6 the host, the peer
  holding a line from its pad): a write into a target stretching SCL 60 ms
  at the address has no completion within 20 ms (no time-out armed), and
  `recover()` under the held SCL reads PE back clear and leaves the host
  idle; an SDA the peer pulls low under a high SCL leaves BUSY standing, and
  a PE cycle clears it with the line still held; when the peer lets SDA go
  (a STOP on the wire) BUSY clears and the next tenure runs exact with no
  `recover()`; `unstick()` frees an SDA held for three SCL falls in three
  pulses, the peer counting three. A START written into that BUSY bus
  parks with no answer in 20 ms, and one written after the PE cycle loses
  its address's first one bit, `i2c_arb_lost`: the reason `start()` reads
  the wire first. In the letter as it stands (ten runs with each board as
  the host): right after that `recover()`, under the hold, a probe of an
  address nobody holds is answered `i2c_line_held` inside `start()` with
  the peer taking no byte, and `unstick()` inside the stretch answers
  `i2c_unstick_clock_held`, SCL still held when it returns and SDA high;
  a request into the held SDA is answered `i2c_bus_busy` inside `start()`
  in 425 us every run (its watch of BUSY), the next after the PE cycle
  `i2c_line_held` at once, the peer counting no SCL fall; the next tenure
  after each runs exact.

### `unstick()` without SysTick, on the STM32H523CE

`test_stm32h5_wait` letter c, I2C2, twenty runs, no failure: with SysTick
stopped `unstick()` answers `i2c_unstick_untimed`, both pads still the
peripheral's; with it running, 0 on the healthy wire.

### The STM32H523CE against an STM32G0B1CB

The STM32H523CE board's partner is an STM32G0B1CB (peer kind 0x03, the
pair header `stm32h5_pair.hpp`'s), running the stm32g0 `twi_peer` on its I2C1 (PB8
SCL, PB9 SDA at AF6), 11 cm of wire and the 1.5 kOhm pull-ups: `y` green
twenty runs of twenty with the H523 the host. The STM32G0's I2C has no
ADDRACLR, no STOPFACLR and no CSI (RM0444 ch. 32 and 5), so letters `u`
and `e` are compiled out against it, each printing its reason; neither
part has an I2C4, so those legs of `q`, `n` and `v` are out too, each
printing which end lacks it (the host's I2C4 hosts, the partner's I2C4
clients). With this host the G0 peer serves the STM32H5 suite's target
requests that its silicon has (10-bit addressing, OA2 masked whole with
the general call, the Fm+ drive, the timing row its delays were solved
for), and letter `w`'s host reads from its own I2C1.

What this partner measures that the STM32H562 peer could not: a TARGET OF
ANOTHER FAMILY on every shape the host has. Writes, reads and combined
tenures exact at Sm, Fm and Fm+ on the interrupt and the engines (q);
255-byte writes at the three speeds, the SCL period equal to the address
phase's (2558 to 2560, 661 and 288 of the host's core cycles at Sm, Fm and
Fm+), so the G0's target never stretched either (g); 10-bit addressing
against the G0's OA1 in 10-bit mode, ADDCODE 0x7A for 0x2C5 (t); a target
acknowledging every address that counted one match, the legal one (r); the
stretch of letter `s` held by a core counting on its HSI16, so a 400 us
hold lasts 393.9 to 407.5 us (DS13560 table 44, -1.85 to +1.56 %) and the
bound takes 7 us less and 8 more, plus its turn, counted in the release
listing of its serve loop at 282 cycles at most (one idle turn of 52
instructions, the path to the hold, the call into the delay and the byte
after it, the flash's wait states on every taken branch), 4.4 us, taken as
5: a write of eight in 3264 to 3270 us, a read in 3668 to 3673. The held
lines of letter `h` are the G0's: its stretch of 60 ms, and its SDA pulled
low once both lines have been high 40 us and let go at its 200 ms (its
HSI16, up to 1.85 % long, and its deadline read every 256 turns of a loop
the listing counts at 10 to 15 cycles, 60 us at most: 203.8 ms, so the
host waits 210).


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
- **The client on the GPDMA as a task**: the client is polled; a program
  moves a target's data on the GPDMA through the resource (letter u does).
- **The host and Stop**: the host takes no part in the power manager's vote,
  so a program must not enter Stop with a tenure in flight (the bus active
  object knows when one is); born with the first program that sleeps
  between tenures.
- **ADDRACLR's one-address rule and the wake's scale** are the program's
  duty, not checked: ADDRACLR with a second address or the general call,
  and a Stop at SVOS4 or SVOS5 with the wake armed (table 108 gives the I2C
  no wake there).
- **The H503 and the H5Ex/H5Fx** are refused by name (manuals not read);
  the pads of packages other than the LQFP48, LQFP64 and LQFP100 are
  checked for bonding by the port alone.

Implemented, not bench-verified:

- **Letters `u` (the automatic clears) and `e` (the CSI) on the
  STM32H523**: they need a partner of this family, and the board's partner
  is an STM32G0, which has neither ADDRACLR nor STOPFACLR nor a CSI; their
  figures above are two STM32H562 boards'. A second STM32H5 running
  `twi_peer` would measure them. The part has no I2C4, so
  every I2C4 leg of the suite is compiled out there with a printed line;
  its I2C3 takes PB4 for SDA, a pad with no Fm+ drive. The H523's
  `twi_peer` itself is judged from the STM32G0B1CB's suite ([the STM32G0
  I2C page](../stm32g0/i2c.md), "On the STM32G0B1CB").
- I2C2 as a target, at Fm and Fm+, and on the engines: letter d runs its
  host at Sm on the interrupt alone, the suite's image holding all sixteen
  GPDMA channels for other letters; an image of its own would.
- I2C3 on the wire: its only SCL on these packages, PA8, is held low by
  the boards' 10 kOhm to the microSD card-detect contacts (Bench findings),
  and PC9 runs to the same socket; a pull-up of about 2.2 kOhm on PA8 (the
  line then idles near 2.7 V, above the input's high threshold), or a board
  with PA8 free, would measure it.
- The SMBus time-outs, the PEC and the alert on the wire, and ES0565
  2.14.3's sequence: an SMBus partner, or a peer arming them, would.
- The digital filter and the analog filter off on the wire; the general
  call and OAR2's narrower masks on the client (letter r runs the widest).
- RELOAD in controller mode (`reload()` with a controller transfer past 255
  bytes): a letter writing more than 255 bytes on the resource would.
- A bus error in a tenure: a second controller racing this one would.
- The bounded wait's `i2c_dma_fault` at STOPF: with the copies above the
  receive channel every late read still let its last byte land (Bench
  findings, letter j); a bus slower to serve the channel than the wait's
  bound would reach it.
- The wake from Stop on the CSI kernel, with ADDRACLR, or with a Stop
  entered while a tenure to this target is in flight: letter x wakes on
  the HSI with ADDR standing, from a bus idle at the Stop.
- The client under a dynamic clock (`prepare()`, `commit()`,
  `fail_over()`): compiled, in no suite. The host's TIMINGR on the bus
  clock is read at each of four rates by `test_stm32h5_clock` letter c,
  with no bus behind it: no tenure has run at a rate a round chose.
