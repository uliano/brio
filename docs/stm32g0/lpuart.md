# LPUART (STM32G0)

This document is for a programmer who needs a serial port that costs
little: one that runs off the 32.768 kHz crystal with every other
oscillator stopped, or one that brings the chip out of Stop on an
incoming character. `Lpuart<n>` is the instance; `LpUart<n, pins, ...>`
is the byte transport over it. The block is the LPUART beside version 4 of
ST's USART, and its driver and its document are the version's: **read
[../st/lpuart_v4.md](../st/lpuart_v4.md) first**, for what the silicon does,
the types and verbs and the suite, and [../st/usart_v4.md](../st/usart_v4.md)
for the transport the two share. This page holds what the STM32G0 decides
around the block - its instances, clocks, lines and pads - and what was
measured on it.

The smallest use, a port on the crystal at 9600 baud:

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
(void)brio::RtcDomain::lse_wait_ready(4'000'000UL);
Low::init(clock, 9600);                       // 9600 is the LSE's ceiling
```

What decides correctness even there: the kernel clock the port is told
to use must be running before `init()`, and the crystal belongs to the
RTC domain ([rtc.md](rtc.md)), so the program starts it there and waits
for it; the rate must sit inside the generator's window (the clock
between 3 and 4096 times the baud rate, so 9600 is the crystal's
ceiling, and `init()` refuses a rate outside it); and the vector is a
shared line whose name changes with the part (`USART3_4_5_6_LPUART1_IRQHandler`
on the G0B1; a program for more than one board binds
`BRIO_STM32G0_LPUART1_HANDLER`, [README.md](README.md), "Vector names
across the boards"). A wake from Stop adds obligations the transport cannot
enforce, listed on the version's page.

## Documents of record

RM0444 Rev 6 - LPUART ch. 34 (the implementation
tables 183/184 it shares with the USART, the baud generator 34.4.7 with
its tables 198 and 199, the low-power management 34.4.14, the registers
34.7), RCC 5.4.21 (LPUART1SEL at bit 10 and LPUART2SEL at bit 8 of
RCC_CCIPR) and the EXTI's table 65 (lines 28 and 35). Errata ES0548
Rev 3: no item names the LPUART; 2.2.4 reaches it in the same way it
reaches the USART, because both are clock-request peripherals (see
"Bench findings"). Code: `stm32g0/lpuart.hpp`, the family's table of facts and
the names, over `stm32g0/device_tables.hpp`, which reads what each part has off
its device header. Family fixture: `test/family_stm32g0/lpuart.cpp` and the
units that must not compile, under `brio check stm32g0`. Test suite: the
version's letters `1` to `4`, run by `test_st_usart_v4` on LPUART1's PB11, which
no STM32G0 has run.

## What the silicon does

**BOTH LPUARTs sit on APBENR1** (LPUART1 at bit 20, LPUART2 at bit 7) -
the header is the authority, and it is not what the USARTs' APB2/APB1
split invites one to guess.

**The vectors are shared, and not with each other.** On the G0B1 class
LPUART1 arrives on `USART3_4_5_6_LPUART1_IRQn` and LPUART2 on
`USART2_LPUART2_IRQn` - the console's own line. On the G071 class
LPUART1 shares `USART3_4_LPUART1_IRQn`; where there is no USART3 at all
(the G03x/G04x/G05x/G06x) it has a line of its own. The rule the reserve
derives it from is the presence of USART3 and of LPUART2. An
application writes ONE handler per line and calls each `isr()` body
from it. The line stays enabled while either port on it is up: releasing one,
or bringing it up again, leaves the other's interrupts alone. The x0 value line has NO LPUART:
`Lpuart<n>` and `LpUart` do not exist there (the driver compiles its
register half only where the header declares `LPUART1_BASE`), while the
baud arithmetic is every part's.

**The wake lines are EXTI 28 (LPUART1) and 35 (LPUART2)**, both DIRECT:
no trigger to choose, no pending bit of the EXTI's own - the
peripheral's WUF is the pending state. Line 35 lives in the EXTI's
SECOND register group, which only the G0B1 class has and which
`stm32g0/exti.hpp` already handles.

**The DMAMUX requests** (table 55): LPUART1's are the two rows the table calls
`LPUART_RX` and `LPUART_TX` with no index, 14 and 15, down among the I2Cs and
the SPIs; LPUART2's are 64 and 65.

## Bench findings

Measured on the driver before its registers were described and its suite
written; no STM32G0 has run it since. On LPUART1's own pad PC1 (AF1) and
LPUART2's PC6 (AF3), each looped back on itself through CR3.HDSEL, with no wire;
the console moved onto LPUART1 went through PA2/PA3 at AF6, the console's own
pair reached by a different alternate function.

**The twenty-bit divisor is the manual's, to the count.** All six rows
of table 198 (LSE, 32768 Hz) land in BRR: 27962, 13981, 6991, 3495,
1748, 874 for 300..9600 baud. Three of the six differ from the manual's
printed value by ONE, and in every case brio's is the nearer: this
driver rounds to nearest where the table truncates (874 gives 9597 baud
against 873's 9608, for a nominal 9600). All ten rows of table 199
(100 MHz) are pinned in the fixture the same way.

**9600 IS the LSE's ceiling and the arithmetic says so**: 19200 baud on
32768 Hz needs LPUARTDIV 437, below the 0x300 floor, and
`lpuart_brr()` returns nothing rather than a divisor the silicon
forbids.

**All four kernel clocks carry it**, byte-exact on the single wire:
PCLK 64 MHz at 115200 (BRR 142222), HSI16 at 115200 (35556) and at 9600
(426667), and the 32768 Hz crystal at 9600 (874) and at 300 (27962).

**AND AT THE RATE ASKED, TIMED.** The single wire shares one divisor at
both ends and cannot tell a wrong one, so a run of each
rate's frames was timed on TIM2 from the first store to TC against their time at
the rate ASKED ([usart.md](usart.md), "The rate on the wire, timed", has the
method and the USART's table).

| run | rate asked | STM32G0B1RE | STM32G071RB |
|---|---|---|---|
| LPUART1 on PCLK, HSI16 | 115200 | 1000, 1000 | 1000, 1000 |
| LPUART1 on HSI16 | 9600 | 1000 | 1000 |
| LPUART1 on the LSE | 9600, 300 | 1004, 1003 | 1002, 1001 |
| LPUART1 on PCLK, the ladder | 115200 .. 8 M | 1000 at every rung | 1000 at every rung |
| LPUART1 through the FIFO; through PRESC /64 | 115200; 9600 | 1000; 1000 | 1000; 1000 |
| LPUART2 on PCLK | 115200 | 1000 | (absent) |

The LSE readings carry HSI16's trim, TIM2 running on it; at 9600 the
kernel is 3.41 periods a bit and the twenty-bit LPUARTDIV of 34.4.7
averages them, the run's length exact where each bit's is not (ES0418
2.13.1 below is about that jitter, a margin and not a rate).

**The wire, not the divisor, is the ceiling.** 115200, 460800 and 921600
are byte-exact on the open-drain loop; 2 Mbaud and above are not, and
what fails is the rise time of the pad's own 40 k pull-up - while the
transmitter's frames at 2, 4 and 8 Mbaud take exactly their time, so the
divisor is right where the loop cannot carry it. 34.4.7's own ceiling
from a 64 MHz kernel is fck/3 = 21.3 Mbaud and this bench cannot reach
it.

**The FIFO and the prescaler are both there** (the LP column of table
184, and the silicon agrees): FIFOEN byte-exact at 115200, PRESC = /64 at 9600
byte-exact, each at the rate asked. There is no OVER8 to choose.

**LPUART2 runs the same way** on its own pad, with its own LPUART2SEL
field and its own APB bit: 8 of 8 bytes at 115200, BRR 142222, its
frames at the rate asked.

**CR2.CLKEN does not stick on either LPUART** while it sticks on all six
USARTs - the third authority on the one row of table 184 that is NOT the
FULL/BASIC split ([usart.md](usart.md) carries the finding).

**The shared vector reaches it**: LPUART1's interrupt was served on
`USART3_4_5_6_LPUART1_IRQn` by a handler that also serves four USARTs,
while the console on USART2 - which shares ITS line with LPUART2 - kept
talking throughout.

**A WHOLE CONSOLE MOVES ONTO IT AND COMES BACK**: `LpUart<1>` on PA2/PA3 AF6, the same task and
the same verbs, clocked by the 32768 Hz crystal at 9600 takes 1061 bytes
of the host's stream byte-exact with BRR 874, then on HSI16 at 115200
takes 9280 bytes byte-exact with BRR 35556, and USART2 comes back to
say so.

**AND THE REASON THE PERIPHERAL EXISTS, measured**: with the console's
USART2 down and LPUART1 on the crystal with `wake_from_stop = start
bit`, a **Stop 1** ended at 589 ms when the host poked one byte - WUF
seen once, the RTC backstop never fired, and **the character that woke
it survived and read back 0xA5**. A start-bit wake ARRIVES BEFORE ITS
CHARACTER DOES, and at 9600 on a 32768 Hz kernel a frame is a whole
millisecond, so the byte has to be waited for; reading RDR the instant
the WFI returns reads an empty register and calls a working wake a lost
byte.

**THE ENGINES ON AN LPUART**, measured and repeated by no test. LPUART1 in
the single-wire loop on PB11 (AF1), driven (`single_wire_push_pull`), its
transmit engine on DMA1 channel 2 and its receive engine on channel 3 in
the CIRCULAR shape over a 64-byte ring, at 1 Mbaud, as USART1
([../st/bdma_v1.md](../st/bdma_v1.md), "Bench findings"): the channel circular at rest
with its three marks armed; 4096 bytes back byte-exact in 40991 us
against 40960 of wire through 64 laps, each counted once, no ring
overrun, no ORE, no fault; a 60-byte burst with the consumer away read
whole; a consumer a lap behind told by one overrun and the next 20 exact;
and 1024 frames through the transmit engine in 1001 thousandths of
their wire time. The LPUART's request codes (table 55's 14 and 15) are
what moved; everything above them is the USART's.

## On the STM32G071RB

The Nucleo-G071RB (DEV_ID 0x460, REV_ID 0x2000) has **one LPUART and not
two**: `lpuart_present(2)` is false, `Lpuart<2>` does not compile there,
and USART2's vector is USART2's alone rather than shared with it.
LPUART1 behaves there as on the bigger part.

**ES0418 2.13.1 is this part's own item and it names this driver's
arithmetic**: the LPUART transmitter jitters when the kernel-clock to
baud-rate ratio is a NON-INTEGER between 3 and 4 (partial workaround on
both revisions - choose a ratio outside the band). The sheet's own
example is the LSE as the kernel clock at 9600 baud: 32768 / 9600 = 3.41.
A caller that wants the band avoided has the numbers here; the
driver does not refuse it, because a jittering transmitter is still a
transmitter and only the application knows what its far end tolerates.

**AND ON THIS DIE THE SHEET'S OWN EXAMPLE COSTS NOTHING**: with
LPUART1 on PA2/PA3 at AF6 with the LSE as its kernel clock and BRR
874 (874 being 256 x 32768 / 9600 rounded), the host reads **1063
bytes in with 0 wrong**. Not reproduced at that rate against that
receiver, which is not a disproof - a jitter item is about margin, and a
1063-byte sample at one baud on one bridge does not measure a margin.

## On the STM32G031K8

LPUART1 exists on the G031 as on every G0, and here it **has a vector of
its own**: `lpuart_irq(1)` is LPUART1_IRQn because there is no USART3 to
share with, and `BRIO_STM32G0_LPUART1_HANDLER` expands to
`LPUART1_IRQHandler` - where on the G0B1 it is USART3's shared name.
`BRIO_STM32G0_USART3_HANDLER` is UNDEFINED on this part, so a suite that
binds the LPUART by that name fails to compile there rather than binding
a wrong line.

**AND ON THIS PACKAGE ITS ONLY BONDED PADS ARE THE CONSOLE'S**, PA2/PA3
at AF6 (the LQFP32 bonds neither PB10/PB11 nor PC0/PC1 - the last two are
not even implemented on this part, DS12992 table 15). That is a gain and
a loss at once: LPUART1 has no pad of its own
there, and three suites gain a console that rides HSI16 while
their subject moves the clock, because this part's USART2 has no
kernel-clock multiplexer at all ([usart.md](usart.md)). LPUART1 at
115200 on HSI16 carried `test_stm32_clock`'s whole ladder, 72 switches
and 1152 loop-back bytes with none lost; and on the board's crystal it
was a 9600-baud console (BRR 874,
0 wrong of 1062) and the start-bit wake that ends a 590 ms Stop 1 there,
as on the Nucleo-64s.

## Not covered yet

The driver's own gaps are on the version's page. On this family:

- **This driver's present form**: "Bench findings" was measured before the
  registers were described and the suite written; no STM32G0 has run it since.
- The receive FIFO's kick on an LPUART: the LPUART's FIFO and its
  request are the USART's, and whether they wedge the same way behind a
  starved channel is read, not measured - the engines themselves ran
  (above); a ring on an LPUART ranked below two copies
  would measure it.
- LPUART2 on any kernel clock but PCLK, and LPUART2 as a wake source
  (its EXTI line 35 is in the second register group; only LPUART1's 28
  has been used to wake a board).
