# The low-power timer (STM32G4)

The STM32G4's LPTIM is version 1b of ST's block, and its driver and its
document are the version's: **read [../st/lptim_v1b.md](../st/lptim_v1b.md)
first**, for what the silicon does, the types and verbs, the examples and
what was measured. This page holds what the STM32G4 decides around the
block: its one instance, the clocks, the triggers, the inputs' sources, the
interrupt and wake lines, the pads. **Nothing of this chapter has run on an
STM32G4**: the driver compiles on every device header of the family and its
suite passes on the block's model.

A program includes `stm32g4/lptim.hpp` and writes `Lptim<1>`,
`LptimPad<sel>` and the tasks. The smallest use, a 1 Hz interrupt on the
crystal, which the program has started
(`brio::Rcc::lse_enable(brio::LseDrive::medium_high)`, ready about 2 s later,
[clock.md](clock.md)):

```cpp
using Beat = brio::LptimPeriodicTick<brio::Lptim<1>>;

brio::Lptim<1>::init();
brio::Lptim<1>::kernel_clock(brio::LptimClock::lse);
if (!Beat::setup(brio::LptimPrescaler::div32, 1023)) {    // 32768 / 32 / 1024
    // no kernel clock, or the timer was already enabled: no beat
}
brio::Nvic::enable(brio::Lptim<1>::irq());

extern "C" void LPTIM1_IRQHandler() { (void)brio::Lptim<1>::isr(); }
```

What decides correctness: the kernel clock it names must be running, and
the pads are named with the alternate function numbers of the part's data
sheet, which nothing in the code can check.

## Documents of record

RM0440 Rev 9: the implementation table (33.3, table 326), the triggers and
the inputs (33.4.2, tables 327 to 329), the option register (33.7.9), the
low-power modes (33.5, table 332), the kernel clock selection (7.4.26,
RCC_CCIPR), the bus enable and reset (7.4.17, 7.4.11), the interrupt table
(table 100), the EXTI lines (table 101, 15.5.7). Data sheet: DS12288 Rev 6
(STM32G474), table 13 for the pads and table 45 for the LSI. The errata sheets
were not read for this chapter.

Code: `stm32g4/lptim.hpp`, the family's table of facts and the names, over
`stm32g4/device_tables.hpp`. Family fixture: `test/family_stm32g4/lptim.cpp`
and the units that must not compile, under `brio check stm32g4`. Test suite:
the version's, `test_st_lptim_v1b`.

## The instance

| | LPTIM1 |
|---|---|
| on which parts | all |
| encoder mode, Input2 | yes |
| base address | 0x4000 7C00 |
| clock gate and reset | RCC_APB1ENR1, RCC_APB1RSTR1, LPTIM1EN and LPTIM1RST |
| kernel clock | RCC_CCIPR.LPTIM1SEL: `pclk`, `lsi`, `hsi16`, `lse` |
| interrupt | `LPTIM1_IRQn` (49), its own |
| wake line | EXTI 37, direct, unmasked out of reset |

The LSE and the LSI keep it counting through Stop 0 and Stop 1 (table 332).
The family has no sleep site yet, so no brio program enters one. `wake_line()`
writes the line's bit of EXTI_IMR2 itself, with interrupts masked for the
read and the write, the register being shared.

**The triggers** (table 327): the ETR pad, the RTC's alarms A and B, TAMP1 to
TAMP3, and COMP1 to COMP7. **The inputs** (tables 328 and 329): Input1 is the
pad, COMP1, COMP3, COMP5 or COMP7; Input2 the pad, COMP2, COMP4 or COMP6. A
part has three, four or seven comparators, and a row whose comparator is
absent is refused, by `configure()` at run time and by `configure<cfg>()` at
compile time. brio has no driver for the STM32G4's comparators yet.

## The pads

| Signal | Pads | |
|---|---|---|
| OUT | PB2 AF1, PC1 AF1, PA14 AF1 | PA14 is SWCLK |
| IN1 | PB5 AF11, PC0 AF1 | |
| IN2 | PB7 AF11, PC2 AF1 | |
| ETR | PB6 AF11, PC3 AF1 | |

On the STM32G474CE's board PB7 is also an I2C line, whose external pull-up
the suite needs off the pad ([../boards/weact-g474ce.md](../boards/weact-g474ce.md)).

## Not covered yet

- Everything on silicon: the suite's program `test_st_lptim_v1b` is built for
  the STM32G474CE and has not run.
- The errata: whether this family's sheets list the two items the driver
  answers, or others, was not read.
- The output as a request of the DMAMUX's generator, and the comparators as
  sources: the family has neither driver.
- `debug_freeze()`: DBGMCU's bit for the timer is not in the table.
- The tickless timebase over it.
