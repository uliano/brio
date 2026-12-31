# Clock - RCC, the regulator scale and the flash latency (STM32F4)

This document is for a programmer who needs an STM32F4 running at a
chosen rate, and for one whose program changes rate while it runs. The
clock task (a task, in brio, is a driver layer with state of its own
that a program names; this one is the type that states the rate) brings
the chip from its reset state (HSI, the 16 MHz internal oscillator,
undivided) to the rate the program names, in the order the manuals
require: the regulator scale, the PLL and, where the rate needs it, the
over-drive, the flash wait states read back, the bus prescalers, the
switch. It is the one place the rate is stated: every driver takes the
clock as an argument and derives its divisors from `Clock::hz` and the
two bus rates beside it, `pclk1_hz` and `pclk2_hz`
([design/clock.md](../design/clock.md) is the model). A static clock is
a type; a dynamic one, `DynamicClock`, is a pack of such types the
program switches between, with the drivers that depend on the rate
listed so that each is told of a change.

The smallest use, from the "How to use it" block below - the
STM32F429I-DISC1's line, then the tag and `init()` first thing in
`main()`:

```cpp
// The STM32F429I-DISC1: its 8 MHz crystal X3.
using SysClock = brio::Clock<brio::ClockSource::pll_hse, 180'000'000, 8'000'000>;

constexpr SysClock clock;
const bool clock_ok = SysClock::init();   // false: a root did not come up - see the CLK verb
```

Line by line: `SysClock` names the rate as a type - the PLL fed by the
HSE (`pll_hse`), 180 MHz out of it, the HSE an 8 MHz root, and the
fourth argument at its default, a crystal (`HseMode::bypass` for a
clock driven into OSC_IN, as the Nucleo-F446RE's line says); the PLL's
ratio, the regulator scale, the over-drive, the wait states and the two
APB dividers are all computed from those arguments when the program is
compiled. `clock` is an empty tag object of that type, the argument
every driver's `init(clock, ...)` takes to read the rate. `init()`
performs the sequence and answers whether it took; `CLK` in the comment
is the console's command that prints the tree as the registers hold it.

What decides correctness even there. `init()` runs before any driver's
own initialization: a driver's divisor is computed from the rate the
clock type claims and not read from the hardware, so a driver
initialized while the chip is still at its 16 MHz reset rate is wrong by
the ratio of the two rates, and nothing refuses it. The answer is read:
`false` means a root did not report ready or a readback did not agree,
the tree is left where it stopped, and the program is not at the rate
its type says - measured on the STM32F429I-DISC1, where a bypass line
never sees HSERDY and a program that ignores the `false` runs on the
HSI with a console divisor meant for 90 MHz ("Bench findings" below).
The arguments must say what the board really has: the HSE's rate and
whether it is a crystal or a bypassed clock are board facts the compiler
cannot check, while a rate outside the datasheets' windows, a PLL ratio
with no exact solution, a rate above the part's ceiling and any rate
above 16 MHz on a part whose ladder was not read are compile errors.
`init()` is written for the reset state and called once; it waits for
each ready flag with a bound (`Rcc::ready_spins`, a million polls) and
never masks interrupts. A USB program needs a rate whose PLL gives
48 MHz on its Q output (`usb_hz`), which 180 MHz does not. On a dynamic
clock the prerequisite is the list of users: a driver on a moving clock
that is not listed does not compile, and a timer refuses a dynamic
clock altogether ([tim.md](tim.md)), as the ADC, the random number
generator, the USB device and the SDRAM do ([adc.md](adc.md),
[rng.md](rng.md), [usb.md](usb.md), [fmc.md](fmc.md)). A user that
cannot follow a rate answers the round `cannot` before the switch, so
the round is refused and nothing moves (an SPI host's ceiling,
[spi.md](spi.md); an I2C target's row, [fmpi2c.md](fmpi2c.md)).

The rest of this page, in order: the documents of record; what the
silicon does (the clock model with its bus ceilings, the way up, the
ladders, the PLL's constraints, the enables' readback, the reset state,
the way down as a park); the types and verbs; how to use it, static and
dynamic; the bench findings, with the dynamic clock walked and the ART
accelerator's switches timed; and what is not covered.

## Documents of record

RM0090 Rev 22 ch. 7 (RCC for the F42x/F43x; ch. 6
is the F405 class's twin), 5.1.4 (the regulator's scales and
over-drive) and 3.5.1 (the wait states, table 12); RM0390 Rev 6 ch. 6,
5.1.4 and 3.4.1 (table 5) for the F446; RM0383 Rev 4 ch. 6, 5.1.4 and
3.4.1 (table 5) for the F411; the errata sheets' 2.2.7 ("Delay after
an RCC peripheral clock enabling", every enable verb here reads its
register back) and ES0206 2.2.12 (over-drive unavailable on silicon
revisions A and Y - the DISC1's part is revision 4/5/B, REV_ID 0x2003,
and over-drive is measured on it). Drivers: `stm32f4/clock.hpp` (`Rcc`,
`Clock<source, hz, hse_hz, hse_mode>`, `Rates<>` +
`DynamicClock<Rates<...>, Users...>`, `apb_hz`), `stm32f4/pwr.hpp`
(`Pwr`: the bus gate, `VoltageScale`, the over-drive pair; the rest of
that block is [pwr.md](pwr.md)'s), `stm32f4/flash.hpp`
(`FlashWaitStates`, `FlashAccel`, and the device signature: `DeviceUid`,
`flash_size_kbytes`, `DeviceIdcode`). The family fixtures are
`test/family_stm32f4/clock.cpp` and `power.cpp` with the negatives that
refuse an unreachable PLL ratio, a rate above the part's ceiling, a rate
on a part whose ladder was not read, a divided HSI, an HSE root without
its rate, a dynamic rate the pack does not name and a position past its
end. The reference suites are `test_stm32f4_platform` letter e for the
static clock and `test_stm32f4_power` letter f for the dynamic one.

## What the silicon does

**The STM32G0's model, with the prescalers no longer pinned.** One
SYSCLK from HSI (16 MHz), HSE (a crystal of 4..26 MHz or a bypassed
clock of 1..50 MHz) or the main PLL; shared prescalers below it - HPRE
for AHB, PPRE1 and PPRE2 for the two APBs - and an enable bit per
peripheral in AHB1ENR/AHB2ENR/AHB3ENR/APB1ENR/APB2ENR that gates its
bus clock (a peripheral whose bit is clear does not answer). What the
G0 stratum could do and this one cannot is run every bus at SYSCLK: the
APBs have ceilings - 45 and 90 MHz on the F42x/F43x and F446, 42 and 84
on the F405 class, 50 and 100 on the F411 (RM0090 7.3.3's cautions and
their twins) - and a core at 180 MHz cannot feed them undivided. So
`Clock::hz` is SYSCLK = HCLK (HPRE stays 1), and beside it the task
states `pclk1_hz` and `pclk2_hz`, each the largest power-of-two
division of HCLK under its bus's ceiling: 45 and 90 MHz at 180, 50 and
100 at 100, both 16 at the reset rate. A driver on an APB asks
`apb_hz(clock, on_apb2)` for the rate that is really its own - the
USART's divisor divides its bus clock, not SYSCLK - and what crosses
the util contract is unchanged: `clock_hz(clock)` is HCLK.

**The way up is a sequence the manuals spell out**, and the task
follows it literally (RM0090 5.1.4, 3.5.1, 7.3.3): the regulator scale
(PWR_CR.VOS) for the target rate is written while the PLL is off and
SYSCLK is HSI - the reset state - and takes effect when the PLL turns
on; the PLL is configured and started; where the rate needs over-drive
(above 168 MHz on the parts that have it) the pair is sequenced
between the PLL's start and the switch to it - ODEN then ODRDY, ODSWEN
then ODSWRDY, the system stalled during the switch, no peripheral clock
yet enabled; the flash latency for the target HCLK is written and read
back (3.5.1: "check that the new number of wait states is taken into
account"), the ART accelerator turned on; the APB prescalers written;
the PLL waited for; the switch, and SWS read back. Entering Stop
disables both the PLL and the over-drive, and the sleep sites of
[pwr.md](pwr.md) put the rate back after the wake (a static `Clock`'s
`init()` run again, or `DynamicClock::restore()`).

**The ladders are the part class's.** Scale 3 up to 120 MHz, scale 2 up
to 144 (168 in over-drive), scale 1 up to 168 (180 in over-drive) on
the F42x/F43x and the F446; scale 2 up to 144, scale 1 up to 168 with
one VOS bit and no over-drive on the F405 class; scale 3 up to 64,
scale 2 up to 84, scale 1 up to 100 and no over-drive on the F411. The
wait states at 2.7..3.6 V: one per 30 MHz band up to 5 at 150..180 on
the 180 MHz parts (RM0090 table 12), the F411's bands 30, 64, 90 and
100 MHz (RM0383 table 5). None of it is in the device header, so the
reserve keys it on the device-select define and knows it for these four
classes alone; five other classes are refused above the reset rate
([README.md](README.md), "Family coverage"). The lower voltage ranges'
columns are declared and not carried: the boards run at 3.3 V.

**The PLL's constraints** (7.3.2): the input divided by M in 1..2 MHz
(2 MHz "to limit PLL jitter"), the VCO in 100..432 MHz, N in 50..432, P
in {2, 4, 6, 8}, Q in 2..15 for the 48 MHz domain (USB OTG FS, SDIO,
the RNG). The task searches an exact ratio at compile time - smallest
M first, the largest legal input - and Q as the smallest divider
keeping VCO / Q at or below 48 MHz: 8 MHz x 180 / 4 / 2 = 180 MHz with
Q 8 (45 MHz - a USB program takes 168 MHz, whose VCO of 336 gives
48 MHz exactly at Q 7); 25 MHz / 16 = 1.5625 MHz x 128 / 2 = 100 MHz
with Q 5 (40 MHz). PLLCFGR is written only while the PLL is off, with
the F446's PLLR field at its reset value 2 and the reserved top bits
kept elsewhere.

**Every peripheral enable reads its register back**: the errata's 2.2.7
says a register written right after its clock enable may not take the
store, and recommends a dummy read of the enable register - the
readback in `io_clock`, `apb1_clock` and their siblings is that read.

**Out of reset** the part runs HSI at 16 MHz as SYSCLK = HCLK = PCLK1 =
PCLK2, FLASH_ACR.LATENCY 0 and the accelerator off, VOS at its reset
scale (scale 1 on the F42x/F43x, scale 2 on the F411 - the register's
reset values differ by class). A rate at or below 16 MHz needs none of
the ladder: `Clock<hsi, 16 MHz>` compiles on every header and writes
nothing but the accelerator's enables.

**And the way down is not the way up backwards - it is a park.** The
manuals give two orderings (3.5.1: the flash latency first on the way
up, last on the way down; 5.1.4: the scale up before the rate and down
after it), and on this family they collapse into one, because three
stores are refused where a fall would want them: PLLCFGR "can be written
only when the PLL is disabled" (7.3.2), the regulator scale "can be
modified only when the PLL is OFF and the HSI or HSE clock source is
selected as system clock source" (5.1.4), and ODEN and ODSWEN are
writable only "when the HSI or HSE is selected as system clock". So a
switch between any two PLL rates has to pass through a root - the
`DynamicClock` below parks on the HSI, stops the PLL and leaves
over-drive - and after the park the machine is at 16 MHz, so everything
that follows is a rise and the rising order is the only one needed. The
park is what a switch costs, and it is measured.

## Types and verbs

- `Rcc` (monostate) - `hsi_enable`/`hsi_ready`/`hsi_wait_ready`;
  `hse_enable(on, bypass)` (HSEBYP written before HSEON)/`hse_ready`/
  `hse_wait_ready`/`hse_bypassed`; `css(on)` (the clock security system
  on the HSE); `pll_enable`/`pll_ready`/`pll_wait(ready)`,
  `pll_configure(PllConfig)` (refused while the PLL is on);
  `sysclk_select(SysclkSource)`/`sysclk_status`/`sysclk_wait`;
  `bus_prescalers(apb1_div, apb2_div)` with HPRE at 1, `apb1_divider`/
  `apb2_divider`/`ahb_undivided` readbacks; `mco1(source, div)` on PA8
  and, where the header has it, `mco2(source, div)` on PC9 with the
  published source codes; the enables `io_clock(port, on)`,
  `ahb1_clock`/`ahb2_clock`/`ahb3_clock` (the latter two where the bus
  exists), `apb1_clock`, `apb2_clock`, each with its readback;
  `ahb1_sleep_clock(mask, on)` and its readback, AHB1LPENR, whether a clock
  of AHB1 runs in Sleep; and the
  reset pulses `ahb1_reset`, `ahb2_reset`, `ahb3_reset`, `apb1_reset`,
  `apb2_reset`. `ready_spins` bounds every wait.
- `Rcc`'s verbs for what is not a SYSCLK root, which other chapters
  call: the LSI (`lsi_enable`/`lsi_enabled`/`lsi_ready`/
  `lsi_wait_ready`, in RCC_CSR beside the reset flags - the watchdog's
  and the RTC's oscillator); the audio PLL (`plli2s_enable`/
  `plli2s_ready`/`plli2s_wait`, `plli2s_configure(PllI2sConfig)`,
  `plli2s_config`, `pll_m`, `i2s_source(I2sSource, on_apb2)`, with
  `plli2s_config_for`; [spi.md](spi.md)'s I2S face); the third PLL and
  the pixel clock (`pllsai_enable`/`pllsai_ready`/`pllsai_wait`,
  `pllsai_configure(PllSaiConfig)`, `pllsai_config`,
  `lcd_clock_divider(LcdClockDivider)`, with `lcd_clock_config_for`;
  [ltdc.md](ltdc.md)); FMPI2C1's kernel-clock select
  (`fmpi2c_kernel_clock(code)`, [fmpi2c.md](fmpi2c.md)); RCC_DCKCFGR's
  TIMPRE (`timpre(on)`/`timpre()`, whose meaning for an instance is
  [tim.md](tim.md)'s `tim_clock_hz()`). Each answers false, or writes
  nothing, on a part whose header declares no such field.
- `PllConfig{m, n, p, q, from_hse}`; `pll_config_for(src_hz, out_hz,
  from_hse)` (m == 0 for none); `apb_divider_for(hclk, ceiling)`,
  `ppre_code(div)`; `RateRegime{known, scale, over_drive}` and
  `regime_for(hclk)` from the reserve's ladder.
- `ClockSource::hsi | hse | pll_hsi | pll_hse`, `HseMode::crystal |
  bypass`, `SysclkSource::hsi | hse | pll`, the constants `hsi_hz`,
  `hse_crystal_min_hz`/`max_hz`, `hse_bypass_min_hz`/`max_hz`, the PLL
  windows.
- `Clock<source, hz, hse_hz = 0, hse_mode = crystal>` - `hz`,
  `pclk1_hz`, `pclk2_hz`, `usb_hz` (the Q output, 0 without the PLL),
  `is_static`, `source`, `uses_hse`, `uses_pll`, `root_hz`, `pll`,
  `regime`, `wait_states`, `apb1_div`, `apb2_div`, `needs_ladder`,
  `init()` (false when a root does not come up or a readback does not
  agree). Refused at compile time: an HSE root without its rate or
  outside the datasheets' windows, a divided `hsi`, an `hse` rate other
  than the root's, a PLL ratio with no exact solution, a rate above the
  ladder or on a part whose ladder is unknown.
- `apb_hz(clock, on_apb2)` - the bus rate a peripheral's divisor
  divides, folding for a static clock; `apb_divider_at(hclk, on_apb2)`
  and `apb_hz_at(hclk, on_apb2)` - THE PRESCALER RULE IN ONE PLACE,
  which `Clock`'s `apb1_div`/`apb2_div` fold and which a driver committed
  by the dynamic clock calls with the NEW rate (the RCC still holds the
  old divider at that moment).
- `Rates<R0, R1, ...>` - the pack of rates a `DynamicClock` may run at,
  each a static `Clock` task, R0 the boot rate.
- `DynamicClock<Rates<...>, Users...>` - `is_static == false`, `hz()`,
  `pclk1_hz()`, `pclk2_hz()`, `usb_hz()`; the discrete-rate surface
  `rate_count`, `rate_hz(i)`, `rate_index()`, `rate_pclk1_hz(i)`,
  `rate_pclk2_hz(i)`, `rate_source(i)`, `rate_regime(i)`,
  `rate_wait_states(i)`, `regime()`, `rate_from_crystal(i)` (the rate is
  on the HSE, bare or through the PLL); `index_of(hz)` - the rate a
  frequency names: of an HSE rate and its HSI twin, the HSE's, and none
  where two HSE rates or two HSI rates share it
  ([the design's rule](../design/clock.md#a-rate-named-by-its-frequency)),
  so a clock round by hertz lands on the crystal's PLL and the HSI's twin
  is asked for by `index_of<Rate>()` - `can_run_at(hz)`,
  `rates_named_by_hz()`, `lists<U>`; `init()` (the boot rate, no switch) and `init<hz>()` /
  `init(hz)` (another rate of the pack to start at); `state()`,
  `run_begins()` and the keyed `set(RateKey, hz)`, the power manager's
  clock round and the one switch (a `RateChange`: `done`, `busy` with
  nothing moved, `refused`, `failed` with the rate it left back, or, if
  the way back fails too, landed on the HSI at 16 MHz - the rate the pack
  must name, `Clock<ClockSource::hsi, 16'000'000>`, wherever the switch is
  compiled, `commit()`'s static_assert); with a crystal's failure inside a
  switch, a start or a `restore()` the clock ends on the HSI, as
  "When the crystal fails inside a start, a switch or a restore" says;
  `fallback_index()`,
  `failure_isr()` (the NMI's body: the fall to the HSI recorded, the tick
  reloaded) and `follow_failure()` (the forced commit, main context);
  `rate_changes()`, the count of the rate record's writes - a switch's or
  a failure's - by which a `delay_us()` that a move cuts starts again at
  the new rate; `rate_settled()`, false while a switch runs (the whole
  of `commit()`) and, while a Stop armed by the sleep site
  (`stop_armed()`, its call) stands, whenever SYSCLK is off the source
  of the recorded rate - every wake under the arm, until the site's
  `disarm()` - while
  which a `delay_us()` is refused, false at once ([the Cortex-M stratum
  page](../cortexm/README.md), "A wait when the rate moves under it");
  `restore()` (the CURRENT rate again after a Stop, no switch) and
  `switching()`. A fixed `Clock`'s `failure_isr<P>()` answers the same
  fall with a clock fault, `CrystalFaultPanic<P>` by default; `Rcc`
  adds `css_failed()` and `clear_css()` beside `css(on)`. Refused at
  compile time: an empty or over-long pack, a rate that is not a static
  `Clock`, a rate the pack does not name, a position past its end,
  `F_CPU` defined.
- `Pwr` (monostate) - `bus_clock(on)` (APB1ENR.PWREN with the readback;
  every other verb opens it first), `scale(VoltageScale)`/`scale()`/
  `scale_exists`/`scale_ready`, `has_over_drive`, `over_drive_enter`
  (ODEN, ODRDY, ODSWEN, ODSWRDY, each waited for), `over_drive_ready`,
  `over_drive_exit` (both bits at once, then ODSWRDY waited DOWN -
  5.1.4's sequence 1 complete), `over_drive_active`.
  `VoltageScale::scale3 | scale2 | scale1`. The rest of the block - the
  Sleep/Stop/Standby ladder, the wake-up pins, the PVD, the backup
  regulator, the debugger's low-power bits - is [pwr.md](pwr.md)'s.
- `FlashWaitStates` - `get`, `set(ws)` with the readback, `needed_for
  (hclk)` from the ladder, `max_latency` from the field's width.
  `FlashAccel` - `prefetch`, `icache`, `dcache` set/get, `icache_reset`/
  `dcache_reset` (refused while the cache is on), `enable_all`.
- `DeviceUid::read()` (three words at UID_BASE), `flash_size_kbytes()`,
  `DeviceIdcode::read()` (DEV_ID, REV_ID from DBGMCU_IDCODE).

## How to use it

The board file's one line, then `init()` first thing in `main()`:

```cpp
// The Nucleo-F446RE: the ST-LINK's 8 MHz MCO into HSE in bypass.
using SysClock = brio::Clock<brio::ClockSource::pll_hse, 180'000'000, 8'000'000, brio::HseMode::bypass>;
// The STM32F429I-DISC1: its 8 MHz crystal X3.
using SysClock = brio::Clock<brio::ClockSource::pll_hse, 180'000'000, 8'000'000>;
// The black pill: a 25 MHz crystal, the F411's ceiling.
using SysClock = brio::Clock<brio::ClockSource::pll_hse, 100'000'000, 25'000'000>;
// A USB program on a 180 MHz part: 168 MHz, whose Q output is 48 MHz exactly.
using UsbClock = brio::Clock<brio::ClockSource::pll_hse, 168'000'000, 8'000'000>;
static_assert(UsbClock::usb_hz == 48'000'000);

constexpr SysClock clock;
const bool clock_ok = SysClock::init();   // false: a root did not come up - see the CLK verb
```

A peripheral's rate: `brio::apb_hz(clock, brio::Usart<2>::on_apb2)`
gives 45 MHz at 180; `clock_hz(clock)` stays 180 MHz for the
timebase and `delay_us`.

A program that moves between rates names the pack and the users it
commits; the first rate is the boot rate, and a driver left out of the
list does not compile:

```cpp
using Top  = brio::Clock<brio::ClockSource::pll_hse, 180'000'000, 8'000'000, brio::HseMode::bypass>;
using Mid  = brio::Clock<brio::ClockSource::pll_hse,  48'000'000, 8'000'000, brio::HseMode::bypass>;
using Rest = brio::Clock<brio::ClockSource::hsi,      16'000'000>;

using SysClock = brio::DynamicClock<brio::Rates<Top, Mid, Rest>, brio::Ticker, Serial>;
constexpr SysClock clock;

SysClock::init();                 // Top: 180 MHz in over-drive (or init<16'000'000>(): start at the HSI)
// during run(), the one switch: the power manager's clock round, the users
// asked, the park and the HSI, then told (util/power.hpp's RateRequested)
brio::post<Pm>(brio::RateRequested{SysClock::rate_hz(1), brio::reply_to<Me, brio::RateOutcome>()});
```

`restore()` is what a sleep site calls after a Stop
([pwr.md](pwr.md)): the CURRENT rate again, with no switch, because
the users already hold the divisors for it.

### When the crystal fails inside a start, a switch or a restore

The clock security system (`Rcc::css(true)`, RM0090 6.2.7 and 7.2.7,
RM0383 and RM0390 6.2.7) watches the HSE from the moment it is ready. On a
failure it stops the HSE and raises the NMI, whose handler calls the
clock's `failure_isr()`. It moves SYSCLK to the HSI, and stops the PLL, only
where the HSE was already feeding the system clock, directly or through
the PLL. A failure under a rate that is running therefore needs nothing
more. One that lands while a sequence is still bringing the rate up leaves
two things undone, because the sequence goes on after the NMI returns:

- ahead of the store of HSEON, that store starts the crystal again, and
  the sequence would go on to a rate the record has already given up;
- while the PLL locks, SYSCLK is still the HSI, so PLLON stays set over a
  PLL without an input, and the sequence would go on to select it.

So the sequence asks whether the failure has landed right before it writes SW.
It asks too at every turn of the waits that a dead crystal could keep waiting
for their whole bound, a million polls, more than half a second at 16 MHz with
no watchdog served: HSERDY, over-drive's two flags, the PLL's lock, SWS after
SW. The wait ends within a few instructions of the NMI's return. The waits on
the HSI, on a PLL's ready flag falling and on a register read back need no
crystal and end by themselves. Every entry
ends with the same act when the failure landed inside it: SYSCLK on the
HSI, the PLL stopped (PLLI2S and PLLSAI too where their shared source is
the HSE, 7.3.2), the HSE stopped, the rate on record read again from the
registers, the kernel tick told. The flash latency, the regulator scale and
the bus prescalers stay as the sequence had them: all of them serve the HSI's
16 MHz, and `follow_failure()` enters the HSI's rate whole. What the program
reads:

| entry | answer | after it |
|---|---|---|
| `init()`, `init(hz)` | false | the HSI, `hz()` the rate the core runs at, `state()` `failed`, `follow_failure()` owed |
| the clock round's switch | `failed` | the same |
| `restore()` | true | the same: the program goes on at the HSI's rate until `follow_failure()` |

`init()` called over a failure nobody has followed ends there too;
`init(hz)` answers false with nothing done in that state, as it does once
the kernel runs. `restore()` called over one enters no root, and writes the
record again where a Stop has changed what the core runs on since. It
answers false only for a root that does not come back with no failure
raised, a crystal that never reports ready: the sleep site then calls its
`OnClockFault`. A failure after a start's last test, a few instructions
before its return, leaves the answer true, and `state()` names it as it
names any later one. A clock round takes the crystal's rate back after
`follow_failure()`; a second `init()` does not. A pack with no rate on the
HSE compiles none of this, and its `failure_isr()` does not compile. A fixed `Clock` has no record to repair: its
`failure_isr<P>()` is a clock fault wherever the failure lands.

## Bench findings

`test_stm32f4_platform` letter e and the console's `CLK` verb, on the
four boards:

- **180 MHz in over-drive on the Nucleo-F446RE** from the ST-LINK's
  MCO in bypass: CR reads HSEON | HSERDY | HSEBYP | PLLON | PLLRDY,
  PLLCFGR 0x28402D04 (M 4, N 180, P 2, Q 8, HSE, R 2), CFGR 0x940A
  (SW and SWS PLL, PPRE1 /4, PPRE2 /2), FLASH_ACR 0x705 (latency 5,
  PRFTEN | ICEN | DCEN), PWR_CR 0x3C000 (VOS 11, ODEN, ODSWEN), PWR_CSR
  0x34000 (VOSRDY, ODRDY, ODSWRDY) - read over SWD after a halt; the
  kernel tick counted 2000 in two seconds of wall time, so the PLL's
  ratio holds to the reload's arithmetic.
- **180 MHz in over-drive on the STM32F429I-DISC1** from its 8 MHz
  crystal: the same registers but HSEBYP clear. THE BYPASS
  CONFIGURATION DOES NOT WORK ON THIS BOARD: with HSEBYP set and the
  MCO route's SB18 open, HSERDY never rises (CR read 0x57E83: HSEON and
  HSEBYP set, HSERDY clear, the PLL never started), `init()` returns
  false at the first wait, and the program that ignores the false runs
  on HSI at 16 MHz with a console divisor meant for 90 MHz - the noise
  on the host that led to UM1670 7.12.1.
- **180 MHz in over-drive on the 32F469IDISCOVERY** from its 8 MHz
  crystal X2: the DISC1's registers again (`CLK` reads sysclk 180 MHz,
  pclk1 45, pclk2 90, usb 45, SWS 2, the PLL locked, HSE a crystal, VOS
  scale 1, over-drive on, 5 wait states, PPRE1 /4, PPRE2 /2), the
  F469/F479 ladder being the F42x/F43x's row for row (RM0386 3.3.2's
  note and table 9, 6.3.3); the console's baud 115089 on the 45 MHz
  PCLK1 its USART3 divides. The USB apps run this board at 168 MHz,
  the rate of the ladder whose VCO (336 MHz) divides to 48 MHz exactly.
- **100 MHz on the black pill** from its 25 MHz crystal: PLLCFGR
  0x25402010 (M 16, N 128, P 2, Q 5, HSE), CFGR 0x100A (PPRE1 /2,
  PPRE2 /1), FLASH_ACR 0x703 (latency 3), VOS 11 with no over-drive
  bits (the register has none).
- The console's baud on each board comes out of `apb_hz`: 115089 on the
  45 MHz PCLK1 (USART2, BRR 391), 115236 on the 90 MHz PCLK2 (USART1,
  BRR 781), 115207 on the 100 MHz PCLK2 (BRR 868) - the three within
  0.2 % of nominal and byte-exact on the wire.
- The 16 MHz reset rate on every one of the twenty-three headers, and
  the ladder-dependent rates on the five known classes, compile
  (`brio check stm32f4`); the F401, F410, F412 and F413 headers refuse
  84 MHz by name.

**The dynamic clock, walked** (`test_stm32f4_power` letter f, on the
Nucleo-F446RE): a pack of nine rates from the top down to the HSI, the
kernel ticker and the console among the users it commits; the table
holds the eight the letter has measured, and the ninth, the 8 MHz HSE
undivided (on this board the ST-LINK's clock in bypass) that letter j's
fall to a faster clock starts from, is not yet measured (below,
"Implemented, not bench-verified"). Each rate
weighed as 100 kernel ticks against the LSE crystal, which is what says
the PLL, the prescalers and the ticker's reload all followed:

| rate | PCLK1 / PCLK2 | wait states | regulator | 100 ticks measured |
|---|---|---|---|---|
| 180 MHz | 45 / 90 MHz | 5 | scale 1 + over-drive | 99975 us (250 ppm fast) |
| 168 MHz | 42 / 84 MHz | 5 | scale 1 | 100006 us (60 ppm slow) |
| 144 MHz | 36 / 72 MHz | 4 | **scale 2** | 100006 us (60 ppm slow) |
| 120 MHz | 30 / 60 MHz | 3 | scale 3 | 100006 us (60 ppm slow) |
| 96 MHz, **the PLL fed by the HSI** | 24 / 48 MHz | 3 | scale 3 | 99578 us (4220 ppm fast) |
| 84 MHz | 42 / 84 MHz | 2 | scale 3 | 100006 us (60 ppm slow) |
| 48 MHz | 24 / 48 MHz | 1 | scale 3 | 100006 us (60 ppm slow) |
| 16 MHz HSI | 16 / 16 MHz | 0 | scale 3 | 99548 us (4520 ppm fast) |

The HSE-rooted rates land within 250 ppm of the crystal; the HSI is
3910..4520 ppm fast, which is an RC oscillator inside its own
specification (DS10693 table 41) and not a defect, and the PLL it feeds
at 96 MHz carries the same error (4220 ppm) - the one rate of the pack
rooted there. **144 MHz is the pack's rate in regulator scale 2**
(RM0390 3.4.1 note: scale 3 to 120 MHz, scale 2 to 144), between scale 1
above it and scale 3 below, ten runs of letter `f` of
`test_stm32f4_power`. A switch costs **106..114 us**, the park on the
HSI dominating both directions. No APB was ever left above its ceiling, and the
console spoke at every rate - the verdict lines themselves are that
evidence.

**On the black pill's STM32F411CE the HSI runs 4 % slow.** The same
letter, over that part's rates from its 25 MHz crystal through the PLL (100,
84 and 48 MHz) and the HSI's 16 MHz, finds the crystal-rooted rates within
250 ppm of the LSE and the HSI's 100 ticks **39 420 to 42 480 ppm long**
over fifteen runs - the oscillator 3.8 to 4.1 % below 16 MHz - with
HSITRIM at its reset value 16 and HSICAL reading 0x6F: outside the data
sheet's +-1 % at 25 C, at the edge of its +-4 % from -10 to 85 C, inside
the -8 to +4.5 % over -40 to 105 C (DS10314 table 39, which adds -8 to
+5.5 % from -40 to 125 C for the parts graded to 125 C; the other three
parts' data sheets give the same first three rows). The -40 to 105 C row
is the band the letter judges an HSI-rooted rate by, since a test cannot
know the die's temperature; a program that needs the HSI within a percent on this part
trims it (RCC_CR.HSITRIM, a gap below).

**A `delay_us()` that a crystal's failure cuts** (`test_stm32f4_power`
letter j, on the STM32F411CE): the fall staged from the tick's interrupt
inside a `delay_us(clock, 500)` - SYSCLK to the HSI, the PLL and the
crystal off, the failure body run through its flag's seam - from the top
rate and from the 25 MHz crystal undivided, both falls to a slower clock
(the part's pack has no rate under the HSI's 16 MHz), timed on the RTC's
sub-seconds: the wait after the fall 518 or 549 us against the letter's
478 to 558, twenty runs of twenty. The same letter against a wait that
does not start again serves 244 to 274 us of the 500. The two refusals
on the same board, twenty runs of twenty each: a wait asked from a
handler inside a switch is refused and served outside one (letter k); a
wait asked from the handler that wakes the chip from a Stop the sleep
site armed is refused, served once that handler's `restore()` has put
the rate back, refused again in the wake of a second Stop under the same
arm, and served once `disarm()` has (letter l).

**A crystal's failure inside `init()`, `init(hz)`, a clock round and
`restore()`** (`test_stm32f4_wait` letter e, on the STM32F411CE, twenty runs
of twenty; the walk of `init(hz)` is made once, as the program starts, and
every run judges it): the fall made by hand as above, at 60 instants along
each call and past it. In every run 54 landed inside `init()`, 55 inside
`init(hz)`, 52 to 54 inside a round's switch and 47 or 48 inside `restore()`,
14 of each start's and 7 to 9 of each of the others' in the PLL's lock, and
every one ended as the table above says and was followed (`follow_failure()`
`done`, the top rate taken back). Against the clock without the repair the
same letter fails at all four entries. The PLL itself: with its crystal
stopped after the lock PLLRDY stands as long as PLLON does, and falls at once
when PLLON is cleared; started without a crystal it never locks.

**THE ART ACCELERATOR'S SWITCHES, EACH TIMED** (`test_stm32f4_flash`
letter `m`, 180 MHz, 5 WS, interrupts masked): a flash-resident loop of
2048 rotate-and-xor rounds over a 32-word table in the flash costs 21656
cycles with everything on, **35550 with the I-cache off**, 39601 with the
prefetch off as well; a loop that only sums the same table costs 8071 on,
**10591 with the D-cache off** (+31 %) and 16193 with all three off. The
round loop does NOT see the D-cache at all - its dependent chain of some
ten cycles a word hides the uncached loads. With both caches off the two
resets are taken (and refused with a cache on), and they leave the
caches COLD: the first call after them 21670 cycles, the second 21643,
ten runs of ten.

## Not covered yet

Driver gaps:
- The AHB prescaler (HPRE other than 1), LSI and LSE as roots or as
  anything (the RTC chapter's; the LSI's verbs are `Rcc`'s, above, and
  the LSE's are [rtc.md](rtc.md)'s), the I2S and SAI PLLs (PLLI2S,
  PLLSAI - the audio and LTDC chapters', whose verbs are `Rcc`'s,
  above), the F446's PLLR output, DCKCFGR's timer prescaler rule (the
  timer chapter states `TIMPRE`; `Rcc::timpre()` writes the bit), the RTC
  prescaler in CFGR, MCO on a pad (the verbs write CFGR; the pads are
  the caller's and nothing measures the output), the CSS interrupt,
  the RCC interrupt register, the sleep-mode enables but AHB1's
  (AHB2LPENR, AHB3LPENR, APBxLPENR - all set at reset, nothing here clears
  one; of AHB1's, [usb.md](usb.md) clears the OTG_HS's ULPI clock).
- The other voltage ranges' wait-state columns (the boards are at
  3.3 V; a 1.8 V design would read table 12's last column into the
  reserve) and the five part classes whose manuals are not on the desk
  ([README.md](README.md)).
- HSI trimming (RCC_CR.HSITRIM): born with a ruler to trim against.
- The Q output on a wire: `usb_hz` is arithmetic here; the USB
  chapter's controller enumerates on it at 168 MHz, which is its
  measurement ([usb.md](usb.md)).

Implemented, not bench-verified: a crystal's real failure (letter j of
`test_stm32f4_power` and letter e of `test_stm32f4_wait` stage its effect by
hand, "Bench findings"); the fall to a FASTER clock,
from the 8 MHz HSE undivided (a crystal, or the ST-LINK's clock in bypass
on the Nucleo-F446RE) that the STM32F429's, STM32F446's and STM32F469's
packs name for letter j - no run on those boards (letter `f` walks the
rate too, and no run has measured it: the table above is the pack
without it); `Rcc::css`, `mco1`/`mco2` (no pad
driven, no counter on the other end), `ahb2_clock`/`ahb3_clock` and the
reset pulses (no letter of this chapter judges them; the drivers on
those buses - [rng.md](rng.md), [fmc.md](fmc.md),
[quadspi.md](quadspi.md) - call them under their own suites), the
one-bit VOS path of
the F405 class (compiled on its headers, no board), and `Clock<hse>`
undivided at run time: the STM32F411CE's pack in `test_stm32f4_power`
names the 25 MHz crystal with no PLL, and letter `f` judges SWS reading
the HSE at that rung and its tick against the wall - its runs would
measure it. Scale 2 and the PLL from the HSI are measured on the
STM32F446; the STM32F411CE's pack names both too (84 MHz in scale 2
between 92 MHz from the HSI's PLL in scale 1 and 48 MHz in scale 3, the
92 MHz rate judged against DS10314 table 39's HSI band on the side it
errs - 92 and not 96, whose +4.5 % would pass the part's 100 MHz), and
letter `f`'s runs there would measure them. The STM32F429 and STM32F469 packs name
neither.
