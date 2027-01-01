# LPUART, the low-power UART beside version 4 of the USART

This page is for a programmer who needs a serial port that costs little: one
that runs off the 32.768 kHz crystal with every other oscillator stopped, or
one that brings the chip out of Stop on an incoming character. The block is
the USART's version 4 ([usart_v4.md](usart_v4.md)) with another baud generator
and fewer modes. The STM32G0, the STM32G4 and the STM32H5 carry it, and one
driver, `brio/st/lpuart_v4.hpp`, serves all three ([README.md](README.md) says
what a version is and how its description is proven).

`Lpuart<n>` is the instance, one function per register fact, and
`LpUart<n, pins, ...>` the byte transport. The transport is the USART's own,
named over this instance, so everything its page says of it - the rings, the
options, the engine slots, `print` over it - holds here, and this page carries
what differs. Which LPUARTs a chip has, on which lines, clocks and pads, is on
the family's page: [the STM32G0's](../stm32g0/lpuart.md), [the
STM32G4's](../stm32g4/usart.md), [the STM32H5's](../stm32h5/usart.md).

The smallest use, a port on the crystal at 9600 baud (an excerpt, on the
STM32G0B1):

```cpp
constexpr brio::UartPins lp_pins{
    .tx = {'C', 1, brio::PinFunction::af1},   // LPUART1_TX, DS13560 table 17
    .rx = {'C', 0, brio::PinFunction::af1},   // LPUART1_RX
};
constexpr brio::UartOptions lse_opts{.kernel_clock = brio::UsartClock::lse};
using Low = brio::LpUart<1, lp_pins, 64, 128, brio::NoDmaEngine,
                         brio::NoDmaEngine, lse_opts>;

extern "C" void USART3_4_5_6_LPUART1_IRQHandler() { (void)Low::isr(); }

brio::RtcDomain::lse_enable(true);            // the kernel clock has to run
if (!brio::RtcDomain::lse_wait_ready(4'000'000UL) || !Low::init(clock, 9600)) { for (;;) {} }
```

What decides correctness even there: the kernel clock the port is told to use
runs before `init()`, and the crystal is the program's to start; the rate sits
inside the generator's window, or `init()` answers false.

## Documents of record

RM0444 Rev 6 ch. 34 (STM32G0: 34.3 the implementation, 34.4 the functional
description, 34.7 the registers), RM0440 Rev 9 ch. 41 (STM32G4), RM0481 Rev 6
ch. 57 (STM32H5). Section numbers here are RM0444's: 34.n is 41.n in RM0440
and 57.n in RM0481, whose registers after CR3 are numbered one higher. Errata:
ES0418 Rev 5 2.13.1 (STM32G071), ES0430 Rev 10 2.17.1 (STM32G4), ES0565 Rev 9
2.17.2 (STM32H562) are one item, the transmitter's jitter below; ES0565 2.17.1
is the USART's DMAT item.

## What the silicon does

**Its baud generator is another arithmetic** (34.4.7): the rate is 256 times
the prescaled kernel clock over LPUARTDIV, a twenty-bit number whose values
below 0x300 are forbidden, and the clock must sit between 3 and 4096 times the
rate. So 9600 baud is the most a 32.768 kHz crystal gives: 19200 would want 437,
under the floor. `lpuart_brr()` answers nothing outside either rule. It rounds
to the nearest divisor where the manual's tables truncate: 874 for 9600 baud
from the crystal, 9597 baud, against the table's 873, 9608.

**It lacks the modes of the low-power column** (34.3): no synchronous mode, no
smartcard, no IrDA, no LIN, no auto-baud, no receiver time-out, no Modbus, and
no OVER8. The receiver takes one sample a bit (34.4.6), so there is no ONEBIT
and no noise flag. It has the FIFOs, the prescaler, half duplex, mute mode,
the character match, flow control, the driver enable, the wake from Stop.

**The driver enable's two times have another unit** (34.4.15):
1 + DEAT x BRR[20:11] periods of the prescaled kernel clock, and 1 + DEAT of them
where those ten bits are 0. BRR being 256 times the periods of a bit, a count is
an eighth of a bit, rounded down. TC rises at the end of the deassertion time, as
on the USART ([usart_v4.md](usart_v4.md), "TC under the driver enable"): on the
STM32H562RG at 2048 cycles a bit, both counts 31, the start bit began 7961 cycles
after the write's first look and TC rose 28 402 after it, where the formula gives
7937 and 28 417. The DE pad was not read there.

**Every LPUART has a kernel clock of its own to choose**, which is what the
wake from Stop needs: one that a Stop leaves running.

**Between 3 and 4 kernel clocks a bit the transmitter jitters**, unless the
ratio is a whole number: the errata sheets of the STM32G071, the STM32G4 and
the STM32H562 say it can lose a receiver, and 9600 baud on the crystal is a
ratio of 3.41. The driver does not refuse the band, since only the program
knows what its far end tolerates.

**A start-bit wake arrives before its character does**: the flag rises at the
start bit, and at 9600 baud the byte is a millisecond away. A program that
reads at once finds an empty register and not a lost byte.

## Types and verbs

- `Lpuart<n>` (`LpuartV4<Chip, n>`) - the surface of `Usart<n>`
  ([usart_v4.md](usart_v4.md), "Types and verbs") with these differences:
  `configure()`, `brr()` and `set_brr()` take the twenty-bit divisor;
  `oversampling(true)` and `one_bit_sampling(true)` answer false; the verbs of
  the modes the block lacks are not there, and its row of the table
  (`features`) says so.
- `LpUart<n, pins, rx_size = 64, tx_size = 256, TxEngine, RxEngine, opts,
  Placement>` - `Uart`'s verbs, defaults and options. An option of a mode the
  block lacks does not compile. The paced receiver's tail is the idle line,
  there being no receiver time-out.
- `lpuart_brr(hz, baud)`, `lpuart_actual_baud(hz, brr)`, `lpuart_min_hz(baud)`
  (3 times the rate), `lpuart_max_hz(baud)` (4096 times) - constexpr.

## How to use it

A port that keeps working while the chip is stopped adds one option:

```cpp
constexpr brio::UartOptions wake_opts{
    .kernel_clock = brio::UsartClock::lse,
    .wake_from_stop = brio::UsartWakeSource::start_bit,
};
```

and leaves the program three obligations the transport cannot enforce
(34.4.14): no transfer on its way when Stop is entered, REACK seen after the
enable, and a DMA reception disabled first. An instance whose chip's table
states no wake line refuses the option at compile time.

## The suite

`test/st/lpuart_v4_suite.hpp` judges it, four letters that the program
`test_st_usart_v4` runs after the USART's ([usart_v4.md](usart_v4.md), "The
suite", says how it is written, run and proven). **No board has run it.** The
instance hears itself through half duplex, on one pad the program reads back,
so it wants no wire:

| Letter | What it judges |
|---|---|
| `1` | the registers after a reset, each verb's bits, what is refused, the modes the block does not have |
| `2` | the divisor: its two rules, the manual's figure for the crystal, and rates timed on the wire through the prescaler |
| `3` | frames of every length and parity, their errors, a break, a character match, the idle line, the FIFO's depth and its overrun |
| `4` | the transport on its interrupt and on the DMA engines, its refusals, `set_baud()` |

On the PC one case more runs it from the 32.768 kHz clock at 9600 baud, with
the source off and then on.

## Not covered yet

Driver gaps: none, every field of chapter 34 is reached.

Not judged by the suite: the wake from Stop, which needs the family's power
driver ([the STM32G0's page](../stm32g0/lpuart.md) has what was measured
there); mute mode, flow control and the driver enable on this block, which are
the USART's code and judged there; a second chip at the far end.

What each chip was measured to do is on its family's page.
