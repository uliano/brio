# IP stratum: ST's USART and LPUART (`st_usart/`)

This page is for a programmer who uses a serial port on the STM32G0, the
STM32H5 or the STM32G4 and wants to know what the driver under it does, for whoever reads or changes that driver, and for whoever
brings up another ST chip that carries the same block. It is both the
stratum's operational page and the document of its two headers,
`brio/st_usart/usart.hpp` and `brio/st_usart/lpuart.hpp`. A stratum is a
directory of `brio/` that is one architectural layer; this one is an IP
stratum, named for a peripheral design that a vendor puts in several of
its chips (an "IP block") rather than for a chip, and written once for
every family that carries it.

An application never names this stratum. It writes the family's names,
kept in the family's own `usart.hpp` and `lpuart.hpp`, and the family
supplies the chip's facts through a traits type - a struct of types,
constants and static functions the templates read, so that they know the
chip without including any of its headers:

| Who | Traits type | Where | The public names |
|-----|-------------|-------|------------------|
| the STM32G0 | `Stm32g0Usart` | `brio/stm32g0/usart.hpp`, `brio/stm32g0/lpuart.hpp` | `Usart<n>` and `Lpuart<n>`, classes deriving from `StUsart<Stm32g0Usart, n>` and `StLpuart<Stm32g0Usart, n>`; `Uart<n, pins, ...>`, `Rs485<...>` and `LpUart<n, pins, ...>`, aliases of `UartTask<...>`; `SyncHost`, `IrdaLink`, `AutoBaud`, `Smartcard`, aliases of the `St...` personalities; `UartOptions`, a struct of the family's own with the members of `StUartOptions` |
| the STM32H5 | `Stm32h5Usart` | `brio/stm32h5/usart.hpp` | the same names, all in that one header: `Usart<n>` and `Lpuart<n>`, classes deriving from the IP's resources; `Uart`, `Rs485`, `LpUart` and the four personalities, aliases; `UartOptions`, an alias of `StUartOptions<Stm32h5Usart>` |
| the STM32G4 | `Stm32g4Usart` | `brio/stm32g4/usart.hpp` | the STM32H5's names, all in that one header, `UartOptions` an alias of `StUartOptions<Stm32g4Usart>`; the traits type's members and their reasons are that header's and [../stm32g4/usart.md](../stm32g4/usart.md)'s |
| the host suite | `SimStUsart` | `brio/host/sim_st_usart.hpp` | none: the suite names the templates itself |

The smallest use, the console on the STM32G0's Nucleo boards as that
family's own page spells it (an excerpt of
[../stm32g0/usart.md](../stm32g0/usart.md), which writes out the setup
it assumes - the clock task, the vector's name on each part; the
STM32H5's console, a complete program, is
[../stm32h5/usart.md](../stm32h5/usart.md)'s):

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

`console_pins` names the two pads with the alternate function the
datasheet gives them (the family's pin table, which nothing in the code
can check); `Serial` is the family's `Uart` on instance 2 with every
other argument at its default - the ring sizes, no DMA engines, the
default options, the handler bodies in flash - which is `UartTask` over
the family's `Usart<2>`; `serial` is an empty tag object, the argument
`print` takes; the handler, under the family's name for the vector,
calls the task's interrupt body; `init()` takes the clock task's tag and
the baud rate.

What decides correctness even there: `init()` after the clock task's,
since the divisor is computed from the rate the clock type claims for
the kernel clock and not read from the hardware; the vector bound to
`isr()` by the program, since nothing else serves the rings; and the
rings' one producer and one consumer, so `write_byte`, `write_bulk` and
`print` over them belong to `main` or an active object's handler (a
component with its own event queue, served one event at a time by the
kernel), never to an interrupt handler. `print` waits until the transmit
ring has taken every byte ([design/serial.md](../design/serial.md)).

The page goes on with what the stratum is, the documents of record and
the comparison the factoring rests on, what lives here, what a family
owes (the traits type member by member), the include contract, what
stays per family, what the silicon does, the types and verbs, the engine
slots, the host suite that proves the files know no chip, what it costs,
and what is not covered.

## What the stratum is

A directory under `brio/` named for a peripheral design instead of for a
silicon: ST's USART, with its low-power sibling the LPUART, a block ST
puts in its STM32 lines register for register. It sits exactly where a
core stratum sits - above `util/`, below the families
([../design/overview.md](../design/overview.md), "A core stratum sits
between util/ and the families that share a core") - and holds the whole
of the chapter that is the block's: the resources over its programmer's
model, the interrupt-driven byte transport above them with its two
optional DMA engine slots and its ISR bodies, and the four polled
protocol shapes.

It was factored at the second family whose register description is
identical, with every release image of the first - the STM32G0's, on
each of its three parts - byte-identical before and after. What makes the block worth a stratum of its own is that its
register description is not similar between the two families but the
same: `USART_TypeDef` has the same twelve words at the same offsets in
both device headers, and every bit definition of CR1, CR2, CR3, BRR,
GTPR, RTOR, RQR, ISR, ICR, RDR, TDR and PRESC sits at the same position
(the STM32H562's header adds identification registers - HWCFGR1/2, VERR,
IPIDR, SIDR - that this driver does not read, and spells the FIFO-off
names of two bits on their own). The STM32G4, the third family, has the
same twelve words and bit positions in `stm32g474xx.h` (RM0440 ch. 40
and 41), and the stratum took it with no line of its own changed.

## Documents of record

| Document | Revision | Chapters used |
|----------|----------|---------------|
| RM0444, STM32G0x1 reference manual | Rev 6 | ch. 33 USART (33.4 tables 183/184 the implementation, 33.5 the functional description, 33.8 the registers), ch. 34 LPUART (34.3 tables 194/195, 34.4, 34.7) |
| RM0481, STM32H52x/53x/56x/57x reference manual | Rev 6 | ch. 56 USART (56.4 tables 624/625, 56.5, 56.8), ch. 57 LPUART (57.3, 57.4, 57.7) |
| ES0548, STM32G0B1 errata | Rev 3 | 2.11.1 (a glitch in the stop bit), 2.11.2 (the prescaler split's documentation), 2.2.4 (no wake on a divided HSI16) |
| ES0418, STM32G071 errata | Rev 5 | 2.12.4 (clearing ABREN during a reception) |
| ES0565, STM32H562/563/573 errata | Rev 9, silicon revision X | 2.16.1 to 2.16.5 (USART), 2.17.1 and 2.17.2 (LPUART) |
| RM0440, STM32G4 reference manual | Rev 9 | ch. 40 USART (40.4 the implementation, 40.5, 40.8), ch. 41 LPUART (41.3, 41.4, 41.7) |
| ES0430, STM32G47x/G48x errata | Rev 10, silicon revision X | 2.16.1 to 2.16.4 (USART), 2.17.1 (LPUART) |

The PDFs and their extracts are each family's (`docs/stm32g0/vendor/`,
`docs/stm32h5/vendor/`, `docs/stm32g4/vendor/`). Where the headers cite a bare section it is
RM0444's. RM0481 carries the same text with one subsection more in each
functional description - "USART clocks" (56.5.3) and "LPUART clocks"
(57.4.3), which RM0444 folds into its block diagram's page - and one
register page more, the FIFO-off view of CR3 (56.8.5, 57.7.5): so
33.5.n is 56.5.(n+1) from 33.5.3 on, 33.8.n is 56.8.(n+1) from 33.8.5 on,
and the LPUART's sections map to ch. 57 the same way.

### The comparison the factoring rests on

The two chapters were compared text against text, the register pages
word by word with the page furniture stripped, and the device headers'
bit definitions macro by macro. What differs, and what each difference
became:

- **The register pages: editorial.** Every bit, field and code is the
  same, including the twelve PRESC codes and a Reserved one forced to
  divide-by-256, the threshold codes 000..101 (101 "TXFIFO becomes
  empty"), WUS's codes, SCARCNT's escape to zero with UE set, and the
  LPUART's twenty-bit BRR with its 0x300 floor and its 3x..4096x window.
  RM0481 states the UE clause on CR3's RXFTCFG and TXFTCFG, which RM0444
  leaves unsaid; the driver writes them with UE clear on both. RM0444
  lets CR2.ADD be written with only the receiver off, RM0481 only with
  UE clear; the driver writes it with UE clear. TXFT is "the TXFIFO
  contains TXFTCFG empty locations" in one and "the number of empty
  locations is greater than the threshold" in the other, over the same
  code list.
- **The functional description: editorial, plus two notes.** RM0481
  adds "The DMAT bit must not be cleared before the DMA end of transfer"
  and the same of DMAR. The transmit engine never clears DMAT before a
  release; the receive engine's kick - the verb `rx_request_restart()`,
  the STM32G0's cure for its FIFO wedge - drops DMAR on a circular
  channel, so whether it runs is a family's trait, the constant
  `Chip::rx_request_restart`: the verb runs only where that constant is
  true, on the STM32G0; it is false on the STM32H5, whose receive ring
  ran starved below copies and recovered without the kick, which shows
  that this starvation did not wedge it, not that no other can
  ([../stm32h5/dma.md](../stm32h5/dma.md), "The engines against the
  chapter").
- **The implementation table: a traits fact, and the one that shaped
  the contract.** Both manuals name three classes - full, basic,
  low-power - and give them DIFFERENT rows. RM0444 table 184: a basic
  USART has no FIFO, no prescaler, no kernel-clock multiplexer, no wake
  from Stop, no smartcard, IrDA, LIN, receiver time-out, Modbus or
  auto-baud, but has synchronous mode. RM0481 table 625: a basic UART
  has the FIFO, IrDA, LIN, the receiver time-out, Modbus, auto-baud, the
  dual clock domain and the wake from Stop, and lacks only synchronous
  mode and smartcard; the table has no prescaler row at all. So the
  family states every row per instance (`StUsartFeatures`), and every
  verb refuses on the row it needs, never on the class.
- **The instances: a traits fact.** USART1..6 and LPUART1..2 on the
  STM32G0 by part; USART1, 2, 3, 6, 10, 11, UART4, 5, 7, 8, 9, 12 and
  LPUART1 on the STM32H56x, fewer on the other H5 lines (RM0481 table
  624).
- **The kernel clock: a traits fact.** RCC_CCIPR's two-bit fields on the
  STM32G0 (PCLK, SYSCLK, HSI16, LSE); RCC_CCIPR1..3's three-bit fields on
  the STM32H5 (the instance's PCLK, PLL2Q, PLL3Q, HSI, CSI, LSE; RM0481
  11.8.40 to 11.8.42), which give every instance a multiplexer.
- **The wake lines, the resets and gates, the vectors, the DMA
  requests, the pads: traits facts.** The EXTI lines are direct on both
  (RM0444 table 65; RM0481 table 157, lines 25 to 37).
- **The errata: all three families carry the stop-bit glitch** (ES0548
  2.11.1, ES0565 2.16.1, ES0430 2.16.2) **and the ABREN clear** (ES0418
  2.12.4, ES0565 2.16.4, ES0430 2.16.3), which the driver answers
  structurally (`auto_baud_off()` refuses with UE set). The STM32G4 adds
  NE set by noise on the start bit with ONEBIT set (2.16.4, as the
  STM32H5's 2.16.5), TC early in synchronous slave mode (2.16.1: no
  slave task here), and the LPUART's jitter at a kernel clock three to
  four times the rate (2.17.1, as the STM32H5's 2.17.2). The STM32H5 adds: DMAT cleared and set again
  stops the requests (2.16.2, 2.17.1: the driver sets DMAT once a
  bring-up), 0.5 stop bits in smartcard reception (2.16.3, revision A
  only), NE set by noise on the start bit with ONEBIT set (2.16.5, not
  fixed: the one-bit sampling does not silence NE there), and the
  LPUART transmitter's jitter at a kernel clock three to four times the
  rate (2.17.2: 9600 baud on the 32.768 kHz LSE is a ratio of 3.41).

No difference is a bit that behaves differently on the two chips; had
there been one, there would be no stratum.

## What lives here, and what does not

- Here: the register bits as constants of the IP (`UsartBits`, named
  after the manual's fields), the frame vocabulary (`UartBits`,
  `UartParity`, `UartFormat`, `UartStop`), the prescaler and the baud
  arithmetic of both generators as pure functions, the chapter's mode
  vocabulary (`UartFifoThreshold`, `UsartWakeSource`, `UsartRequest`,
  `AutoBaudMode`, `MuteConfig`, `DriverEnableConfig`, `LinConfig`,
  `SyncConfig`, `SmartcardConfig`, `IrdaConfig`), the flag surfaces
  (`UsartFlag`, `UsartClear`, `UsartInterrupt`), the contract
  (`StUsartChip`, `StUsartFeatures`, `StUsartOptions`, the engine
  concepts), the resources `StUsart<Chip, n>` and `StLpuart<Chip, n>`,
  the task `UartTask` with its rings, its counters (each saturating at
  its top), its two engine slots and its two ISR bodies, the ready-made
  options `StUartOptions<Chip>`, and the four personalities.
- Not here, by design: which instances a part has and which rows each
  carries, the reset and the clock gate, the kernel-clock multiplexer
  and what its codes are worth, the interrupt line and its controller,
  the wake line's EXTI mask, the pads and their alternate functions, the
  DMA controller and its request numbers. Those are the contract, and
  each family answers them in its own header - where the public names
  also live, so an application never spells a chip-traits type.

## What a family owes: the `StUsartChip` concept

One traits type, stated in the family's own `usart.hpp` and checked
there with a `static_assert` (`Stm32g0Usart`, `Stm32h5Usart`; the host's
`SimStUsart` is checked the same way in its own header). It serves both of the IP's
designs: every per-instance answer is a template on the instance's kind
(`StUsartKind::usart` or `StUsartKind::lpuart`) and number, so the
answer is a compile-time constant. Every member is here because a line
of the driver needs it.

The types:

| Member | Why it exists |
|--------|---------------|
| `Regs` | the register block of one instance, with the manual's member names (`CR1` ... `PRESC`); the bit layout inside is the IP's (`UsartBits`) |
| `Irq`, `Interrupts` | what the family's interrupt controller calls a line, and the controller with `enable` / `disable` |
| `Guard` | the RAII critical section the interrupt-enable verbs take around a read-modify-write the handler shares |
| `Platform` | the brio Platform the byte rings are built on |
| `Wake` | the EXTI's mask for a wake line: `interrupt(line, on)` and `interrupt(line)` |
| `Pins`, `PinSel`, `PinSpeed` | the family's pin set (members `tx` and `rx`), one pad's selection, and the output driver's slew class |
| `KernelClock` | the multiplexer's codes, one of them named `pclk` (the instance's bus clock, the reset value on every family) |
| `DmaRequest`, `DmaPriority`, `NoEngine` | what the family's DMA calls a request and a level, and its empty engine slot (`present = false`) |
| `Options` | the task's options type: `StUartOptions<Chip>`, or a struct of the family's own with the same members (`StUsartOptions` checks them) |

The constants:

| Member | Why it exists |
|--------|---------------|
| `default_tx_speed` | the TX pad's slew class unless the options say otherwise |
| `rx_dma_priority`, `tx_dma_priority` | the receive engine's level by default (the family's highest: a starved receive overruns) and the transmit engine's (a starved transmit idles the line and loses nothing) - docs/design/dma.md |
| `fifo_depth` | the FIFOs' depth, eight on every family (RM0444 table 184, RM0481 table 625, RM0440 40.4) |
| `copy_crossover` | the run length from which `write_bulk()` copies with the runtime's `memcpy` rather than its byte loop: a fact of the core and the memory, measured per family (24 bytes on the STM32G0, 8 on the STM32H5; 8 on the STM32G4, not measured there) |

The per-instance answers, each `C::template name<kind, n>()`:

| Member | Why it exists |
|--------|---------------|
| `present` | does the part have the instance; the resource's `static_assert` |
| `regs`, `irq` | where its block sits, and its line |
| `features` | its row of the implementation table (`StUsartFeatures`: `full`, `fifo`, `prescaler`, `clock_select`, `synchronous`, `smartcard`, `irda`, `lin`, `receiver_timeout`, `auto_baud`, `exti_line`) |
| `header_has<kind, n, fact>` | the family's device header's own run-time answer (its instance macros), the second opinion the `has_*()` verbs return |
| `bus_clock(on)`, `reset()` | the clock gate and the reset pulse |
| `select_kernel_clock(code)`, `kernel_clock()` | the multiplexer, written and read - asked only where `features.clock_select`; the write answers false, and writes nothing, for a code the family does not offer (the STM32H5's two reserved codes), which the resource's `kernel_clock()` passes on |
| `dma_rx_request`, `dma_tx_request` | the two request numbers the task's engines are armed with |

The clock, the pads and the engines:

| Member | Why it exists |
|--------|---------------|
| `follows_core(code)`, `core_divisor(code)` | whether a kernel clock follows the program's clock (a clock change moves it, and `commit()` rewrites BRR), and by which constant divisor of the clock tag's rate; the default arrangement asks a divisor of 1 of `pclk` |
| `fixed_kernel_hz(code)` | the rate of one that does not follow; 0 where that rate is not one constant - the clock type decides it (the STM32H5's HSI, after the divider its clock task sets) or the clock does not run - and then the task asks `kernel_clock_hz<Clock>()` in `init()` and in the clock-tag forms of its baud verbs, refuses the forms that take a rate alone at compile time, and refuses a code worth 0 under the clock at `init()` |
| `survives_stop(code)` | whether it runs in Stop, which a wake from Stop needs |
| `kernel_clock_running(code)` | whether the source behind a code runs now; `init()` asks it of every code but the bus clock and answers false, touching nothing, when it does not. The STM32H5 reads the ready flags; the STM32G0 answers true, unmeasured |
| `kernel_clock_hz<Clock>(code)` | its rate for a clock type, checked apart (`StUsartChipClock`) where a clock is in hand: `kernel_hz<Clock>()`, `init()`, the clock-tag baud verbs |
| `pins_valid(pins)`, `pins_valid_single(pins)`, `pad_valid(sel)` | the family's pin table as constexpr predicates the task's `static_assert`s call |
| `Pad<sel>` | the pad as a type: the family's own pin type, whose `function(code[, setup])`, `input(pull)` and `release()` the task calls directly - a wrapper of the family's in between would move the order in which the compiler emits the pin's out-of-line functions, which the gate measured |
| `pad_function(sel)`, `pad_output(speed)`, `pad_pulled()`, `pad_single_wire(open_drain, speed)`, `pad_open_drain_pulled()`, `pad_hold(high)` | the alternate-function code a selection carries, and the five setups a pad is handed over in, returned as values so the call folds |
| `engines_distinct<Tx, Rx>()`, `engine_claimed<Engine, Owner>()` | two engines of one transport must name two channels, and an engine's channel is claimed for its request (`util/dma_owner.hpp`); what a channel is, is the family's DMA's |

### What the STM32H5's traits type states

`Stm32h5Usart` (`brio/stm32h5/usart.hpp`; RM0481 Rev 6), member by
member as the code sets it. `Regs` is `USART_TypeDef` (`stm32h562xx.h`,
the same twelve words); `Irq` is `IRQn_Type`, `Interrupts` and `Guard`
the Cortex-M33's NVIC and PRIMASK guard (`cortexm/`); `Platform` is
`Stm32h5Platform<>`. `Wake` is `Stm32h5NoWake`, whose two verbs refuse:
no instance states a wake line, the wake from Stop being declined on
this family ([../stm32h5/usart.md](../stm32h5/usart.md) says why).
`Pins`, `PinSel` and `PinSpeed` are the family's pin table
(`stm32h5/pin.hpp`), and `Pad<sel>` its `Pin`. `KernelClock` is
`UsartClock`, the CCIPR codes 0 the instance's bus clock (PCLK2 for
USART1, PCLK1 for the instances on APB1, PCLK3 for LPUART1), 1 PLL2Q, 2
PLL3Q, 3 HSI, 4 CSI, 5 LSE (11.8.40 to 11.8.42). `follows_core` is true
for the bus clock alone, `core_divisor` 1 (the clock task keeps every
prescaler at 1); `fixed_kernel_hz` is 4 MHz for the CSI, 32768 Hz for
the LSE and 0 for the HSI (whose rate is the clock type's: 11.8.1's
HSIDIV divides the kernel clock too, and the clock task sets it) and for
PLL2's and PLL3's Q outputs (whose rates the program's clock type names,
[../stm32h5/clock.md](../stm32h5/clock.md)); `kernel_clock_hz` answers
the HSI's rate per clock type and each Q output's rate where the type
runs it, 0 where it does not, so a task on a Q output the type does not
run is refused at `init()`. `select_kernel_clock` writes the six codes
and refuses the two reserved ones. `survives_stop`
is true for the HSI, the CSI and the LSE (RM0481 11.4.9), false for the
PLL outputs, which stop in Stop, and nothing
reads it while no instance states a wake line. `DmaRequest`,
`DmaPriority` and `NoEngine` are the GPDMA's vocabulary
(`stm32h5/dma_engine.hpp`) and its empty slot; the engines a port names
are `stm32h5/dma.hpp`'s, `dma_rx_request` and `dma_tx_request` return each
instance's request from RM0481 table 142 (0xFF where the part class has
none), `engine_claimed` claims the engine's channel for one owner, and
`rx_dma_priority` and `tx_dma_priority` state the GPDMA's high level and
its low level with a high weight.
`Options` is `StUartOptions<Stm32h5Usart>`. `fifo_depth` is 8 and
`copy_crossover` 8, measured on the M33
([../stm32h5/usart.md](../stm32h5/usart.md), "Bench findings").

Per instance: `present` from `stm32h5/device_tables.hpp`, which reads
the device header's base addresses; `regs` and `irq` (USART1_IRQn ...
LPUART1_IRQn) from the same tables; `features` from table 625 - a full
instance every row, a basic one every row but `synchronous` and
`smartcard`, LPUART1 `fifo`, `prescaler` and `clock_select`;
`clock_select` true on every instance, `exti_line` 0xFF on every one.
`header_has` asks the header's IS_*_INSTANCE macros; `bus_clock` and
`reset` act on RCC_APB1LENR / APB1LRSTR (USART2, 3, 6, 10, 11, UART4, 5,
7, 8), APB1HENR / APB1HRSTR (UART9, UART12), APB2ENR / APB2RSTR
(USART1) and APB3ENR / APB3RSTR (LPUART1); `select_kernel_clock` and
`kernel_clock` on the CCIPR fields. Table 625 has no prescaler row: the
traits state `prescaler` true on every instance because USART_PRESC is
in every instance's register map (56.8.15) - an inference from the
register description, not a bench reading on a basic UART (the
implemented-but-not-bench-verified list below).

## The include contract

`st_usart/usart.hpp` includes `kernel/platform.hpp`, `util/clock.hpp`,
`util/dma_owner.hpp`, `util/placement.hpp`, `util/ring.hpp` and
`util/stream.hpp`; `st_usart/lpuart.hpp` includes `st_usart/usart.hpp`.
Nothing else: no vendor header, no family header. A family's
`usart.hpp` includes it beside its own headers; apps and family drivers
keep including the family's header, never this one. The files compile
on the host, which is what makes the host suite below possible.

## What stays per family

The instances and their rows; the pin table and the alternate
functions; the reset, the clock gate and the multiplexer; the interrupt
lines - shared between instances on the STM32G0, so one handler calls
several `isr()` bodies - and the vector names an app binds; the EXTI
lines; the DMA controller, its engines and its request numbers; the
copy crossover; whether the family places `.fast_text` (the task's last
template parameter, `util/placement.hpp`'s tag, runs `isr()` and
`dma_isr()` through `Hot<P>`); the public names; and every measurement
- each family's page is where its bench findings live
([../stm32g0/usart.md](../stm32g0/usart.md) and
[../stm32g0/lpuart.md](../stm32g0/lpuart.md) are the first).

A public name is a class of the family's own where an application
already names it: the STM32G0's `Usart<n>` and `Lpuart<n>` derive from
the IP's resources and its `UartOptions` is its own struct, because a
type's name is part of every task's symbol and the linker orders the
long-branch veneers (the short jumps it adds in front of a call that
does not reach) to an SRAM-placed handler by symbol - aliases moved two
images that place a handler in SRAM, on two parts, the code unchanged.
The STM32H5 keeps the same shape, and its `UartOptions` is an alias:
no image of it existed before the stratum.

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
generator divides by 1666). A rate between two rungs of kernel / n is
not reachable by choosing the oversampling: at a 64 MHz kernel clock,
7.5 Mbaud is n = 8.53, 5 % from either neighbour. And what the divisor divides
is `usart_ker_ck_pres`: the KERNEL clock the CCIPR multiplexer chose,
AFTER the PRESC prescaler - never PCLK by assumption. Which clocks the
multiplexer offers, and which of them follow the program's clock, is
the family's (StUsartChip's `KernelClock`, `follows_core`,
`core_divisor`, `fixed_kernel_hz`).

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
read three PE with the clear after the read and six with it before
(`test_stm32_serial` letter `4`); the task clears first.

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
instance hears every byte it sends. The STM32G0's whole bench suite is
built on it. Where the line has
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

## Types and verbs

- `StUsart<Chip, n>` (a family's `Usart<n>`) - the instance. `regs()`,
  `irq()`, `bus_clock(on)`, `features` (the instance's StUsartFeatures),
  the capability constants read off it (`is_full`, `has_prescaler`,
  `has_fifo_mode`, `has_synchronous_mode`, `has_lin_mode`,
  `has_receiver_timeout`, `has_smartcard_mode`, `has_irda_mode`,
  `has_auto_baud_mode`, `fifo_depth`, `exti_line`, `has_clock_select`)
  and the family's device header's own
  run-time twins (`has_fifo()`, `has_autobaud()`, `has_lin()`,
  `has_irda()`, `has_smartcard()`, `has_half_duplex()`,
  `has_flow_control()`, `has_driver_enable()`, `has_wake_from_stop()`,
  `has_synchronous()`).
- The configuration verbs, every one enable-protected:
  `kernel_clock(Chip::KernelClock)`, `configure(UartFormat, brr)`,
  `stop_bits(UartStop)` (the 0.5/1.5 codes `UartFormat` cannot name),
  `oversampling(over8)`, `prescaler(UsartPrescaler)` (the twelve codes;
  a Reserved one is REFUSED, because 33.8.14's note says the silicon
  turns it into divide-by-256), `fifo(bool)` (turning it on REFUSED in
  LIN or IrDA mode, and `lin()` / `irda()` refusing with it on - 33.8.1),
  `fifo_thresholds(rx, tx)`, `swap`, `invert(tx, rx, data)`,
  `msb_first`, `half_duplex`, `one_bit_sampling`, `overrun_disable`,
  `flow_control(rts, cts)`, `driver_enable(DriverEnableConfig)`,
  `mute_mode(MuteConfig)`, `character_match(ch)`,
  `receiver_timeout_enable` + `receiver_timeout(bits)` (the ENABLE is
  enable-protected and the VALUE is not - 33.8.7 lets RTOR move on the
  fly, so they are two verbs), `block_length(blen)`,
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
- `StLpuart<Chip, n>` (a family's `Lpuart<n>`, `st_usart/lpuart.hpp`) -
  the same surface with the LPUART's answers: the twenty-bit divisor,
  the low-power column, the verbs for what that column lacks accepting
  only "off".
- `UsartFlag` / `UsartClear` / `UsartInterrupt` - every ISR bit by BOTH
  names the register description gives it (`rxne` and `rxfne`, `txe` and
  `txfnf`), every ICR twin, every CR1 enable.
- The options - the constexpr struct that is the task's options template
  argument, after the two engine slots: `StUartOptions<Chip>`, or a
  struct of the family's own with the same members (the STM32G0's
  `UartOptions`; `StUsartOptions<O, Chip>` checks them): `kernel_clock`, `prescaler`, `over8`, `fifo` +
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
- `UartTask<Res, pins, rx_size = 64, tx_size = 256, TxEngine, RxEngine,
  opts, Placement = InFlash>` (a family's `Uart<n, pins, ...>` and
  `LpUart<n, pins, ...>`) - `Placement` is where the two interrupt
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
  byte is on its way out, BRR written with UE down at the commit),
  `set_baud(hz, baud)` (never waiting: `busy`, `unreachable`, `closed`
  or `done`, nothing written but on `done`), `tx_tail_frames` (two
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
- A family's `Rs485<...>` - the same task with the driver enable filled
  in. **`OneWire` is NOT a task here**: 33.5.15 is a bit, so single-wire
  is the task with `half_duplex` in its options, where the AVR stratum
  spells a task.
- `StSyncHost<Chip, n, pins, ck>`, `StIrdaLink<Chip, n, pins>`,
  `StAutoBaud<Chip, n>`, `StSmartcard<Chip, n, pad, ck>` (a family's
  `SyncHost`, `IrdaLink`, `AutoBaud`, `Smartcard`) - polled tasks over the resource, with no ring
  and no interrupt of their own: they are protocol shapes used a few
  characters at a time, not byte transports. A ring-fed version of any
  of them is a `Uart` with that shape's own `configure()` call.
- `usart_brr(hz, baud)` / `usart_brr_over8(hz, baud)` (SIBLING VERBS,
  not one verb with a bool - the measured reason is
  [../stm32g0/usart.md](../stm32g0/usart.md)'s "What the default buys,
  and what an option costs"), `usart_actual_baud` /
  `usart_actual_baud_over8`, `usart_min_hz` / `usart_min_hz_over8`,
  `usart_kernel_hz(ker, presc)`, and the LPUART's `lpuart_brr`,
  `lpuart_actual_baud`, `lpuart_min_hz`, `lpuart_max_hz` - constexpr,
  and the host suite pins the chapter's own examples.

## The engine slots

The task's two optional slots take a family's DMA engines; with the
family's empty slot (`present = false`, the default) every engine branch
compiles to nothing. What a present engine must offer is
`StUsartTxEngine` and `StUsartRxEngine`, checked where a task names it:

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

Two families fill them: the STM32G0 (`stm32g0/dma.hpp`'s `DmaTxEngine`
and `DmaRxEngine`) and the STM32H5 (`stm32h5/dma.hpp`'s, over the GPDMA).
What the task's comments say of the FIFO wedge, its kick and the watch
was measured on the STM32G0 ([../stm32g0/usart.md](../stm32g0/usart.md),
"The two optional DMA engine parameters" and "The receive FIFO under a
starved channel") and cites RM0444's DMA chapter; the kick is the
family's trait `rx_request_restart`, and the STM32H5 runs without it, its
ring measured at 10 Mbaud under thirteen copies, and starved only when
ranked below them ([../stm32h5/dma.md](../stm32h5/dma.md)).

## The proof that it knows no chip

`brio/host/sim_st_usart.hpp` is a second realization with no silicon
under it: four register blocks in RAM at the IP's offsets - USART1 full,
USART2 basic as the STM32G0 has it (no FIFO), USART3 basic as the
STM32H5 has it (the FIFO, no synchronous mode, no smartcard), LPUART1 -
with the FIFOs modelled as deep as FIFOEN makes them, ISR's conditions
computed from the entries at every read, the error flags carried with
each entry and shown when it reaches the head, the sticky flags cleared
only through ICR, the line raised by every enabled cause, and a witness
that counts every write of a UE-protected field while UE stands. Its
bus clock runs at half the core, so the divisor path the STM32G0 never
takes is taken. The host suite `test_st_usart` judges over it: the baud
arithmetic of both generators against the manuals' worked examples; the
refusals by row on both basic shapes; the enable rule (no protected
write in any case); the words a bring-up leaves and the pads claimed
before UE rises; the FIFO transmitter refilling eight places an entry,
the one-register one a byte an entry, the wire in order, the edge told
once; the paced receiver drained by RXFT and its tail by the time-out;
the errors counted and the dropped bytes told to the ring; the ORE storm
cleared and ended on both receivers; `set_baud` and `commit`; the
LPUART's divisor, its idle tail and a clock that does not follow; the
half-duplex wire, the wake from Stop and the release; and the
smartcard, synchronous and IrDA personalities' words. What it does not
model is time: the receiver time-out, the idle line and the wake are
raised by hand, and the engines are not simulated.

## What it costs

The figures are the families' and live on their pages; the ones that
are the IP's shape, measured on the STM32G0B1RE at 64 MHz and two flash
wait states ([../stm32g0/usart.md](../stm32g0/usart.md), "What the
default buys, and what an option costs" and "Where the hot paths run
from"):

- the FIFO transmitter's per-character loop is eight instructions in the
  release image (a load of ISR, a test, a branch, a byte load, a step, a
  store of TDR, a compare, a branch), the ring read as a run and
  released once an entry;
- a print of 4096 bytes takes 515 entries of 295 cycles in the default
  (TXFT at "empty", 37.1 cycles a character), 4098 of 109 without the
  FIFO and 4096 of 183 riding TXFNF - the trap the default avoids;
- under `InRam` both bodies come out shorter from SRAM on that core,
  the veneer counted.

## Bench findings

The bench findings are each family's. The STM32G0's are
[../stm32g0/usart.md](../stm32g0/usart.md) and
[../stm32g0/lpuart.md](../stm32g0/lpuart.md), the chapter exercised
by `test_stm32_serial` and the engines by `test_stm32_dma`;
two of them belong to the block and are the reason for code here: the
error flags cleared before the RDR read that pops their entry (six
parity errors read as three otherwise), and WUF's re-entry when nobody
clears it. The STM32H5's are [../stm32h5/usart.md](../stm32h5/usart.md):
USART1's asynchronous task, its transmit FIFO refilled from its
threshold and its cost measured (the platform suite's letter s), and a
console both ways on the bench boards; the STM32G0's serial suite's
letters - the error flags, the wake, the personalities - have not run
there. The STM32G4's are [../stm32g4/usart.md](../stm32g4/usart.md):
USART2 as the console and its transmit cost (the platform suite's letter
s); no other instance, personality or engine has run there.

### The receiver's deferred report

ON A GAPLESS STREAM FROM A FASTER SENDER, THIS USART NOW AND THEN DEFERS
ITS REPORT OF A CHARACTER. RXFNE (RXNE with the FIFO off) rises at the
end of the character's stop bit or, in some frames, some 7/16 of a bit
after the NEXT character's start edge (6/16 under OVER8), the frame on
time on the wire. A program that stamps characters when RXFNE rises
reads such a stamp late by up to half a bit, and a span between two
stamps errs by as much. It is the block's: the STM32G0B1CB's USART1 and
the STM32H523CE's USART2 do it alike, each receiving from the other
board's `usart_peer` (one die of each part measured).

MEASURED, by letter `E` of each family's serial suite
([../stm32g0/usart.md](../stm32g0/usart.md) and
[../stm32h5/usart.md](../stm32h5/usart.md), "The receiver's deferred
report"). The far peer blasts frames back to back, and one polled loop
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
(the serial suites' `robust_span`) takes it off when the deferred frames
are sparse, and not when two of three are deferred. Both serial suites
charge it whole: half a bit at every end of every span their rate
verdicts judge.

## Not covered yet

Driver gaps, each with its reason (every field of both chapters is
implemented):

- **The synchronous slave** (CR2.SLVEN, DIS_NSS, the underrun flag UDR):
  the register verbs exist on the resource, no task does - born with a
  first program that is clocked by a far master.
- **A synchronous link's data path**: the master's CK, polarity, phase
  and LBCL are built and measured on the pad; a link needs a second node
  on CK, TX and RX, which no bench pair carries.
- **The LIN protocol layer** (identifiers, checksums, a second node):
  the break is sent, detected and timed; the layer above is an
  application's.
- **A gap in a run the epoch did not move for**, under a receive engine:
  an overrun is counted when it is seen and the FIFO's characters ahead
  of it are still to come, so a consumer that looks in between sees
  `rx_skips()` move at that look and not at the run that holds the gap;
  moving the epoch again at each look until the channel has passed the
  FIFO's nine characters takes off most and not all, and why it leaves
  those is not known (the STM32G0's letter `6`).
- **Smartcard block mode's end-of-block flag**: BLEN + 4 characters did
  not raise EOBF on a loop, because the block counter is reset while
  the USART transmits (33.8.7) and a loop's transmitter is its own
  sender; a real card would settle it.

Implemented, not bench-verified:

- **Every verb on the STM32H5's silicon but the asynchronous transport of
  USART1, USART2 and USART3**: the factoring was judged by the STM32G0's
  images and the host suite, and the STM32H5 has run USART1's task,
  USART3's on its half-duplex wire (on the bus clock with the GPDMA, and
  at 1 Mbaud on PLL2's and PLL3's Q outputs), and USART2's task and
  receive engine across the pair of boards, on the bus clock from 9600
  baud to 10 Mbaud and on the HSI, CSI and LSE kernel clocks, the
  prescaler at /4 and /8 ([the STM32H5 USART
  page](../stm32h5/usart.md)), and nothing else; the rows of table 625
  on the other instances and the personalities would be measured by a
  serial suite on a pair of instances, as the STM32G0's does there.
- **A kernel clock that follows the core through a divisor other than
  1** (`core_divisor`): taken by the host suite alone; no family has one
  yet.
