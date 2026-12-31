# Clock (CH32X035)

This document is for a programmer bringing a CH32X035 to the rate the
program wants, and for one who needs the clock block itself: the
peripheral gates, the reset flags, the clock output pad. The main clock
of this series is where brio's clock model
([design/clock.md](../design/clock.md)) meets its simplest silicon: one
root, the 48 MHz internal RC oscillator (the HSI), and one divider
(HPRE) between it and every block on the chip. A static
`Clock<ClockSource::internal, hz>` names a rate the root divides into
exactly and is the one truth every driver derives from: a driver asks
the clock type for its rate and computes its own divisors from it,
nothing is read from the hardware. A `DynamicClock` moves the divider at
run time with its users committed first. `Rcc` beside them is the block
itself: the root and its trim, the divider as it stands, the clock
output, the peripheral gates and resets, and the reset flags.

The smallest use, which is most programs:

```cpp
using SysClock = brio::Clock<brio::ClockSource::internal, 48'000'000>;
constexpr SysClock clock;

int main() {
    SysClock::init();                     // first: 48 MHz, two wait states
    Serial::init(clock, 115200);          // drivers ask the tag
    brio::Ticker::init(clock);
}
```

`SysClock` is the type, `clock` an empty tag object of it, the argument
every driver's `init` takes to learn the rate; `init()` moves the
divider from its reset value (/6, 8 MHz) to the rate the type names,
with the flash's wait states set around the move. Three things decide
whether that works. `init()` runs before any driver's: a driver computes
its divisor from the rate the type claims, so a port or a ticker
initialized on a chip still at its 8 MHz reset rate with a 48 MHz
clock type runs six times too slowly, and nothing refuses it. The rate
must be 48 MHz divided exactly by one of HPRE's dividers (1 to 8, then
16, 32, 64, 128, 256): any other rate is a compile error, never a
rounded one. And `init()` answers false when the oscillator never
reports ready, leaving the tree untouched; the program decides what to
say about a boot that stayed at the reset rate.

The rest of this page, in order: the documents of record; what the
silicon does; the types and verbs; how to use it, the moving clock and
the clock output included; the bench findings, the whole ladder of rates
among them; and what is not covered.

## Documents of record

The CH32X035 reference manual V1.8 (3.2 for the
reset sources, 3.3 and figure 3-2 for the tree, 3.3.2 for the HSI,
3.3.3.4 for the clock output, 3.4.1 to 3.4.9 for the registers, 20.3.1
for the flash's wait states) and the CH32X035/X033 datasheet V1.7
(table 3-9 for the HSI's accuracy and start-up, table 2-1 for the pad
the clock output needs). The header is
[brio/ch32x035/clock.hpp](../../brio/ch32x035/clock.hpp); the reference
suite is `test_x035_clock` (a suite's letter, below, is one command key
of its console and the group of verdicts it runs, `z` the key that runs
them all).

## What the silicon does

- **One root.** The HSI, a 48 MHz RC oscillator, is on out of reset and
  ready (HSION and HSIRDY both 1), and the manual recommends not turning
  it off (3.3.2); SYSCLK is the HSI - there is no PLL, no crystal
  oscillator, no low-speed RC and no clock switch (3.3.1, 3.3.3.1). Its
  accuracy after the factory calibration is -1.7 to +1.6 per cent over 0
  to 70 C and -2.6 to +2.2 over -40 to 85 C, and it starts in 1.5 to 3.5
  us (datasheet table 3-9).
- **The calibration and the trim.** HSICAL[7:0] is the factory's value,
  loaded at reset and read-only; HSITRIM[4:0] is the user's, superimposed
  on it, 16 at reset - "48MHz +-1%" - at "about 110KHz per step"
  (3.4.1). HSICAL reads 0x53 on the CH32X035F8U6, and the trim takes a
  step each way (measured).
- **One divider.** HCLK is SYSCLK through HPRE[3:0]: codes 0 to 7 divide
  by 1 to 8, codes 8 to 15 by 2, 4, 8, 16, 32, 64, 128 and 256 - the two
  halves overlapping on 2, 4 and 8 - and the reset value is 0101, /6, so
  the chip wakes at **8 MHz** (3.4.2). Every rate the chip can run at is
  48 MHz divided by one of those. The dividers /1 to /6, /8 and /16 are
  measured, each through the low code where two divide alike.
- **No bus prescaler.** Everything below HB runs at HCLK - the USARTs'
  divisors count HCLK (14.3), the timers and the rest the same - so a
  peripheral's rate is the clock's and nothing else, and `pclk_hz` is
  `hz` - a USART's divisor measured as HCLK / baud at every rung of the
  ladder below. What does not run at HCLK is the tree's other branches
  (figure 3-2): SYSCLK/1024, some 47 kHz, for the auto-wakeup and the
  independent watchdog - whose start forces the HSI on for good
  (3.3.3.3) - the ADC's own divider, the USB clock, and SYSCLK/6 for the
  flash's programming interface.
- **The flash's wait states follow HCLK** (20.3.1): 0 up to 12 MHz, 1
  up to 24 MHz, 2 up to 48 MHz, the fourth code invalid - FLASH_ACTLR
  holds that field and nothing else. The three codes read back as the
  ladder below moves (measured).
- **A note with no bit.** 3.4.2 closes HPRE's description with "when the
  prescaler factor of the HB clock source is greater than 1, the
  prefetch buffer must be turned on", and no register of the manual has
  a prefetch-buffer bit; WCH's own clock setup divides HCLK and touches
  nothing else. The driver does the same, and on the CH32X035F8U6 every
  divided rung, /2 to /16, ran that way (measured).
- **The clock output** carries SYSCLK or the HSI (CFGR0.MCO = 100 or
  101; every other code, nothing) on **PB9** as an alternate push-pull
  output (3.3.3.4; the datasheet's pin table). PB9 is bonded on the
  LQFP64M, the LQFP48 and the two 28-pin packages, and on neither
  20-pin one.
- **The gates.** Three enable registers, one bit a block (3.4.5 to
  3.4.7): RCC_AHBPCENR for the DMA, SRAMEN (the SRAM's clock in Sleep,
  not the SRAM's clock), the USB host/device controller and the USB PD
  controller - its reset value 0x00021004, those last three on
  (measured); the PB2 register for AFIO, the three ports, the ADC, TIM1,
  SPI1 and USART1; the PB1 register for TIM2, TIM3, the window watchdog,
  USART2 to USART4, I2C1 and PWR. The reset registers mirror them
  (3.4.3, 3.4.4), and the HB one holds three lines alone - the USB
  host/device controller's, the PIOC's and the USB PD's (3.4.9): the DMA
  and the SRAM have none.
- **The reset flags accumulate** in RCC_RSTSCKR until RMVF is written
  (3.4.8): LPWRRSTF, WWDGRSTF, IWDGRSTF, SFTRSTF, PORRSTF, PINRSTF and
  OPARSTF. On this silicon RMVF is a level, not a pulse: written 1 it
  reads back 1 (measured on a CH32X035F8U6, where the CH32V203's clears
  itself), so `clear_reset_flags()` writes it and then clears it,
  leaving nothing standing. The system reset has more sources than flags
  (3.2.2): a core deadlock, an OPA output going high, a USB PD hard reset
  (whose flag, the manual says, is the software reset's) and an ADC
  watchdog reset among them.
  The manual gives two reset values for the register: its register table
  (table 3-1) says 0x0C000000, PORRSTF and PINRSTF, and 3.4.8's own bit
  table gives PINRSTF a reset value of 0. On the QFN20 there is no reset
  pin at all, and there 3.4.8's value is the silicon's (measured).

## Types and verbs

Vocabulary: `ClockSource` (`internal`, the one root), `sysclk_max_hz`
(48 MHz), `hpre_divider(code)` and `hpre_for(src_hz, hz)` (the HPRE
code that divides exactly, the low code where two do, 0xFF where none
does), `Bus` (`hb`, `pb2`, `pb1` - where a gate and a reset line sit),
`McoSource` (`none`, `sysclk`, `hsi`), `clock_timeout_turns` (every
wait for HSIRDY is bounded).

`Rcc`, the block, monostate (a type with no instances, every verb a
static function over the one block):

| verbs | what they do |
|---|---|
| `enable(bus, mask)`, `disable(bus, mask)`, `enabled(bus, mask)` | a peripheral's gate, by the `rcc_*` masks of device.hpp |
| `reset(bus, mask)` | a peripheral's reset line pulsed, its gate left alone, true when pulsed; on `hb` the mask is RCC_AHBRSTR's; the power controller's line refused, false and nothing written (bench findings) |
| `hsi_on()`, `hsi_ready()`, `hsi_start()` | the root read, and asked for with a bounded wait (it is on out of reset; a program that stopped it gets it back) |
| `hsi_trim(t)`, `hsi_trim()`, `hsi_calibration()` | the user trim written and read, the factory value read |
| `hpre_code()`, `hpre(code)`, `hclk_hz()` | the divider as it stands, a raw store, and the rate the registers say |
| `mco(src)`, `mco()` | the output multiplexer alone - the pad is `Mco`'s |
| `reset_flags()`, `clear_reset_flags()` | RCC_RSTSCKR's flags read without disturbing them, and RMVF written and cleared again |

`Mco`, the clock output as a task: `has_pad` (PB9 bonded or not, from
the part table), `init(src)` - the pad claimed and the multiplexer set
in one verb, false and nothing done on a package without the pad -
`off()` and `source()`.

`Clock<ClockSource::internal, hz>`, the static clock: `hz` (HCLK),
`pclk_hz` (the same), `sysclk_hz` (48 MHz), `hpre_code`, `is_static`.
A rate that is not 48 MHz divided exactly by an HPRE divider is a
compile error, never a rounded one. `init()` asks for the HSI, raises
the wait states to what the faster of the current and the new rate
needs, moves HPRE, then sets the new rate's own wait states - false,
the tree untouched, if the HSI never reports ready; `restore()` is
`init()` again, for a program coming back from a sleep that stopped
the tree.

`DynamicClock<Boot, Users...>`, the runtime regime - the CH32V00x's
shape: `Boot` names the root undivided (`Clock<internal, 48'000'000>`,
enforced), `init<hz>()` and `init(hz)` start at another rate - a rate
no divider reaches is a compile error or false - and the one switch is
the power manager's clock round, the keyed `set(RateKey, hz)`, which
asks the `Users` (each a `ClockUser`: `serves(hz)`, `prepare(hz)`,
`commit(hz)`, checked where the list is written) whether they may move,
waiting for none, moves the divider and tells every user in list order,
answering a `RateChange` (`done`, or `busy` with nothing moved when a
user had work in flight); `state()` and `run_begins()` tell the
situations apart (`failed` never arises: the series has no crystal
oscillator); the wait states are raised before a rise and lowered after
a fall. A driver that derives a rate from the clock and is not in the
list is refused where it is initialized with the dynamic clock's tag.
`hz()`, `pclk_hz()`, `can_run_at(hz)`, `lists<U>`, and the
discrete-rate surface a delay table is indexed by: `rate_count` (16),
`rate_hz(i)`, `rate_index()`. `restore()` writes the current rate's
divider and wait states again, telling the users nothing - their rate never
changed. This stratum has no sleep site to call it: the verb keeps the
interface of the families that have one. A Stop or a Standby of
this part keeps the registers, HPRE among them, and wakes on the HSI, its one
root (RM 2.3.3, 2.3.4), so a wake moves no rate; no sleep chapter here has
measured it. `rate_changes()` counts the writes of the rate record
and `rate_settled()` says whether the record names the rate the core
runs, false inside a switch, `init()` and `restore()` alone (the divider
moves before the record there): what a busy-wait asks ([../qingke/README.md](../qingke/README.md),
"A wait when the rate moves under it").

## How to use it

The static clock, which is most programs:

```cpp
using SysClock = brio::Clock<brio::ClockSource::internal, 48'000'000>;
constexpr SysClock clock;

int main() {
    SysClock::init();                     // first: 48 MHz, two wait states
    Serial::init(clock, 115200);          // drivers ask the tag
    brio::Ticker::init(clock);
}
```

`Clock<ClockSource::internal, 8'000'000>` is the reset clock named out
loud; 16 MHz, 9.6 MHz or 187.5 kHz are rates too, and 20 MHz is a
compile error.

A clock that moves, with the ticker and a console as its users:

```cpp
using Boot = brio::Clock<brio::ClockSource::internal, 48'000'000>;
using SysClock = brio::DynamicClock<Boot, brio::Ticker, Serial>;
constexpr SysClock clock;

SysClock::init();                 // 48 MHz
brio::post<Pm>(brio::RateRequested{SysClock::rate_hz(1), brio::reply_to<Me, brio::RateOutcome>()});   // during run(): the one switch, a clock round
                                  // the round: the ticker and the port asked, HPRE /8, both told
```

The clock output, where the package has PB9:

```cpp
if (!brio::Mco::init(brio::McoSource::hsi)) {
    // a 20-pin package: no pad for it
}
```

The reset causes at boot, before anything clears them:

```cpp
const uint32_t flags = brio::Rcc::reset_flags();
brio::Rcc::clear_reset_flags();
const bool watchdog = (flags & (brio::rcc_iwdgrstf | brio::rcc_wwdgrstf)) != 0u;
```

## Bench findings

The reference suite is `test_x035_clock` (26 verdicts in `z`, nothing
wired) on a CH32X035F8U6 - WCH's evaluation board in its QFN20 edition,
over a WCH-LinkE - with the reset flags from `test_x035_platform`'s
letter `a`. What they measured:

- **The tree after `init()`** (letter `a`): RCC_CTLR reads 0x5383 - the
  HSI on and ready, the trim at its centre of 16 and the factory
  calibration HSICAL at 0x53 - CFGR0 reads zero, HPRE at /1 and the
  clock output carrying nothing, and FLASH_ACTLR 0x2, the two wait
  states 48 MHz wants; the console's two gates, USART2's and port A's,
  are open. RCC_AHBPCENR read 0x00021004 at the top of main(), before any
  driver had touched it: SRAMEN and the two USB controllers' gates on out
  of reset, as 3.4.5 gives it.
- **The whole ladder, down and back up** (letter `b`), through a
  `DynamicClock` whose users are the ticker and the console's own port,
  so every line below left the chip through the divisor computed for the
  rate it names:

  | HCLK | HPRE code | wait states | the console's BRR | the rate it gives |
  |---|---|---|---|---|
  | 48 MHz | 0 (/1) | 2 | 417 | 115107 |
  | 24 MHz | 1 (/2) | 1 | 208 | 115384 |
  | 16 MHz | 2 (/3) | 1 | 139 | 115107 |
  | 12 MHz | 3 (/4) | 0 | 104 | 115384 |
  | 9.6 MHz | 4 (/5) | 0 | 83 | 115662 |
  | 8 MHz | 5 (/6) | 0 | 69 | 115942 |
  | 6 MHz | 7 (/8) | 0 | 52 | 115384 |
  | 3 MHz | 11 (/16) | 0 | 26 | 115384 |

  At every rung, on the way down and on the way up, a 500 us wait was
  served and the rung's line read clean - at 8 MHz with the divisor's own
  rate 0.64 per cent fast. The letter also times twenty 500 us waits
  against the tick at each rung, the ticker and the delay's table both
  committed by the switch, and holds them to 10 to 12 ticks (the bound's
  arithmetic is beside the letter); the tick's own period at every rung
  is letter `h`'s, below. The switch writes nothing of the tree but HPRE and FLASH_ACTLR,
  so every divided rung ran with nothing turned on for the prefetch
  buffer 3.4.2 asks for and no register has. A rate no divider reaches,
  7 MHz, is refused with nothing changed.
- **The trim takes a step each way** (letter `c`): 16 to 17 and then to
  15, each read back and the centre restored after, with a console line
  read clean at each of the two trims.
- **The HSI against a crystal, and the trim's step in hertz**
  (`test_x035_usart` letter `j`, the desk's CH32V006K8U6 on its 24 MHz
  crystal timing a gapless run of 4000 frames at 1 Mbaud - a divisor of
  48, so the oscillator's error alone - on its own clock): -2480 to -2701
  ppm at the factory calibration and the trim's centre over two sessions'
  runs - -0.25 per cent, inside table 3-9's -1.7 to +1.6 per cent; the
  oscillator wanders by tens to a few hundred ppm between runs a fraction
  of a second apart. Stepped from 7 to 28, every step raises it, by 71
  to 183 kHz, the mean 116 to 118 kHz
  against the manual's "about 110KHz" (3.4.1): -25610 ppm at 7, -292 at
  17 - the trim nearest 48 MHz on this die - and +25302 at 28.
- **The HSI calibrated by a crystal, as an instrument does it**
  (`usart_peer` under `test_ch32_serial`'s letter `1`, this die timing
  the same far crystal): the CH32V006K8U6 sends a
  gapless run at 1 Mbaud, this part counts the HCLK cycles between the
  first and the last frame and so measures its own rate - 47.849 to
  47.870 MHz at the trim's centre (-3154 to -2718 ppm over the sessions),
  47.972 to 47.996 MHz at 17 - moves HSITRIM to the step nearest 48 MHz
  and keeps the measured rate for its arithmetic. Each run after that
  reads the crystal within 250 ppm of the rate kept (+202, -62, +77 in one
  session, +37, +248, +158 in another):
  the oscillator's wander bounds what a calibration is worth, and a
  program that needs better calibrates again before it needs it.
- **The rate against a host's clock** (letter `d`, six runs, its lines
  time-stamped by a host on an NTP-disciplined clock, each bracket's two
  lines of one length sent on a tick's edge): 3000 to 10000 ticks at
  every rung, down the ladder and back up - 2100 to 2715 ppm slow at 48
  MHz with the core spinning, the HSI's error the crystal measured, and
  1220 to 2310 at the rungs below, the fastest at 3 MHz; between two
  passes over the same rung a minute apart the oscillator wanders by up
  to 400 ppm.
- **The tick counts HCLK / 1000 at every rung** (letter `h`, TIM1 at PSC
  0 counting the same HCLK over 200 ticks): 9599992 for 9600000 at 48
  MHz down to 599996 for 600000 at 3 MHz - the poll's grain, no rung's
  period a cycle off. So the rungs' brackets disagree because the
  oscillator does, not the tick.
- **The HSI runs faster with the core asleep** (letter `d`'s last four
  brackets, four runs, each pair a few seconds apart): at 48 MHz, the
  core sleeping between ticks in `idle()` shortened the bracket by 385
  to 481 ppm against the core spinning; at 3 MHz by 90 to 370. What the
  core does - its current, the die's temperature, the flash's fetches -
  moves the oscillator by some hundreds of ppm, and a rung's figure is
  the load it ran under; which of those it is was not separated.
- **The clock output's multiplexer** (letter `e`): the source field takes
  SYSCLK, the HSI and nothing, and reads each back; `Mco::init()`
  answers false on this package, which does not bond PB9, and `off()`
  leaves the field carrying nothing.
- **Every gate opens and closes** (letter `f`, ten runs), each written
  and read back one at a time and left as it was found: DMA1's on HB;
  AFIO's, port B's and C's, ADC1's, TIM1's, SPI1's and USART1's on PB2;
  TIM2's, TIM3's, the window watchdog's, USART3's, USART4's, I2C1's and
  PWR's on PB1. USART1's is among them on a package that offers no
  USART1 column ([usart.md](usart.md)): the gate is the die's, not the
  package's. The three HB gates on out of reset - SRAMEN's, the USB
  host/device controller's and the USB PD's - close and open again; the
  console's own two, USART2's and port A's, closed and opened with the
  console drained, leave the port speaking after. A reset pulse on
  I2C1's line leaves its gate open, and `reset()` answers false for the
  power controller's line, writing nothing - the next finding is why.
- **A reset pulse on the power controller's line cut the part off its
  debug port.** The gates letter pulsed RCC_APB1PRSTR.PWRRST after every
  gate had opened and closed; the console fell silent before the next
  verdict drained, and the debug port answered "failed to connect" until
  the supply was cycled - on a package with no reset pin, where a hand on
  the supply is the only way back. Observed once and not repeated on
  purpose: the driver refuses that line, and the suite pulses I2C1's
  instead.
- **RMVF is a level** (`test_x035_platform` letter `a`). After a clear
  that wrote RMVF alone, RCC_RSTSCKR read 0x01000000 - the flags
  cleared, the bit standing - where the CH32V203's bit clears itself.
  `clear_reset_flags()` writes it and then clears it, and after that the
  register reads zero.
- **A power-on raises PORRSTF without PINRSTF** (the same letter): the
  flags at the boot after the probe's programming read 0x18000000 -
  SFTRSTF and PORRSTF, a power-on and the probe's resets behind them -
  and no PINRSTF, in both runs. Of the manual's two reset values for
  this register, 3.4.8's bit table is the silicon's on this package,
  which has no reset pin.
- **The reset flags one event at a time** (`test_x035_clock` letters `g`
  and `r`, the flags cleared before each event and a word in `.noinit`
  telling the next boot which event it was): the probe's reset alone
  (`reset halt`, `resume`, four times), a programming session ending in
  it (twice) and the system reset through PFIC_CFGR's SYSRST with its key
  (RM 7.5.2.10, three times) each boot to SFTRSTF and nothing else - the
  probe's reset reads as the software's, as on the CH32V203
  ([../ch32vx03/platform.md](../ch32vx03/platform.md)); the `.noinit`
  word survived the programming.

- **`delay_us()` is refused inside a switch** (`test_x035_wait` letter `c`,
  twenty runs): asked by a handler inside `commit()`, refused; by the same
  handler outside it, served.
- **A clock round under a wait restarts it in full** (`test_x035_rubato_clock`,
  twenty runs, TIM2 timing the part before the move and the part after it at
  each one's own rate; the least the two parts add up to is given). Under the
  preemptive kernel, a round 100 us into `delay_us(600)`: 736 to 741 us in
  all from 48 MHz to 6, 711 or 712 from 6 to 48.

## Not covered yet

Driver gaps, each with its reason:

- **Stopping the HSI**: `hsi_on()` reads it and no verb clears HSION -
  it is the one root, the manual advises against it, and a program that
  wants the core stopped wants a sleep, whose chapter is not written
  here ([README.md](README.md)).
- **The branches this file does not set**: the ADC's divider (CLK_DIV,
  the ADC chapter's), the auto-wakeup's SYSCLK/1024 (its chapter's; the
  watchdog's needs no setting, [watchdog.md](watchdog.md)), the USB clock (the USB chapters').
- **Closing the USB blocks' gates at boot**: RCC_AHBPCENR has them open
  out of reset and nothing here closes them - born with the USB chapters,
  or with a current measurement that says what closing them saves.
- **A trim loop as a driver task** that steers HSITRIM against an
  outside reference (a crystal across a link, a host-timed bracket, the
  USB's start of frame): `usart_peer` steers it against its DUT's crystal
  with `hsi_trim()` and its own arithmetic (the bench findings); a task of
  this stratum is born with a program that keeps its clock calibrated
  while it runs.
- **A reset pulse on the power controller's line**: `reset()` refuses
  it - declined because the one pulse given cut the part off its debug
  port until its supply was cycled (the bench findings). What that pulse
  does to the part, whether to the regulator's setting, to the debug
  module or to both, is a measurement for a supply the bench can cycle
  without a hand.

Implemented but not bench-verified, each with what would measure it:

- **The rate a Stop or a Standby wakes at**: from the manual (above); a wake
  timed against a host's clock would measure it.
- **The clock output's waveform**: the multiplexer is measured (letter
  `e`); what leaves PB9 wants a package that bonds it and a counter on
  the pad.
- **The other reset flags**: `reset_flags()` reads them all and letter
  `g` has seen SFTRSTF and PORRSTF alone; the watchdogs' are caused and read
  by the resetting letters of `test_st_iwdg_v1` and `test_st_wwdg_v1`; the
  low-power and the OPA's are each a reset of its chapter's, which a letter
  of that chapter would cause, and PINRSTF wants a package that bonds the
  reset pin.
