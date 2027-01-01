# bxCAN - the controller area network (STM32F4)

This page is for a programmer who puts an STM32F4 on a CAN bus, or tests one
with no bus at all in loop-back. The block is ST's bxCAN and its driver is
`brio/st/bxcan.hpp`: how to use it, what it promises, what the block does and
what was measured are in [../st/bxcan.md](../st/bxcan.md). This page states
what the STM32F4 decides around the block - which instances a part has, the
clock that feeds them, interrupt lines, pads and errata - and
`brio/stm32f4/can.hpp` gives the driver's types the names a program uses:
`Can<n>` the instance, `CanPins` its two pads.

A node at 500 kbit/s on the STM32F446's PA11 and PA12:

```cpp
#include "stm32f4/can.hpp"

using Bus = brio::Can<1>;
constexpr brio::CanPins pads{.rx = {'A', 11, brio::PinFunction::af9},
                             .tx = {'A', 12, brio::PinFunction::af9}};
constexpr auto timing = brio::can_timing_for(brio::apb_hz(clock, false), 500'000);
static_assert(brio::can_timing_valid(timing), "no exact 500 kbit/s from this PCLK1");
```

and then the sequence of [../st/bxcan.md](../st/bxcan.md), "The smallest use".
`apb_hz(clock, false)` is PCLK1 as the clock task's type states it
([clock.md](clock.md)), so the clock's `init()` comes first.

## Documents of record

- RM0090 Rev 22 chapter 32 (the STM32F405 to F439) and RM0390 Rev 6 chapter 30
  (the STM32F446): the block.
- DS10693 Rev 11 table 11 (the STM32F446), DocID024030 Rev 10 table 12 (the
  STM32F429) and DS11189 table 12 (the STM32F469): the alternate functions.
- The errata sheets of "Errata" below.
- The device headers of `third_party/cmsis-device-f4/`: which part has which
  instance, its address, gate, reset and lines.

## The instances

| | CAN1 | CAN2 | CAN3 |
|---|---|---|---|
| On which parts | all but the F401, F410 and F411 | the same | F413, F423 |
| Base address | 0x4000 6400 | 0x4000 6800 | 0x4000 6C00 |
| Clock gate and reset, RCC_APB1ENR and RCC_APB1RSTR | bit 25 | bit 26 | bit 27 |
| Filter banks | 28, shared with CAN2 | CAN1's | not known |
| Line of the mailboxes | `CAN1_TX_IRQHandler` 19 | `CAN2_TX_IRQHandler` 63 | `CAN3_TX_IRQHandler` 74 |
| Line of FIFO 0 | `CAN1_RX0_IRQHandler` 20 | `CAN2_RX0_IRQHandler` 64 | `CAN3_RX0_IRQHandler` 75 |
| Line of FIFO 1 | `CAN1_RX1_IRQHandler` 21 | `CAN2_RX1_IRQHandler` 65 | `CAN3_RX1_IRQHandler` 76 |
| Line of the status changes | `CAN1_SCE_IRQHandler` 22 | `CAN2_SCE_IRQHandler` 66 | `CAN3_SCE_IRQHandler` 77 |

- An instance the device header does not declare does not compile, and the
  vocabulary - the frame, the bit timing, the filter words - is there on every
  part, so a portable program can name a bit rate anywhere.
- **The bit time is counted in periods of PCLK1**, 45 MHz on an STM32F446 at
  180 MHz.
- **CAN2 filters through CAN1's registers**: `Can<2>::filter_clock(true)` opens
  CAN1's clock, and `Can<1>::release_instance()` shuts it for both.
- **Every filter verb of `Can<3>` refuses.** How many banks its own block has
  is a fact of RM0430, which was not read, and the device header gives the
  three instances one structure, so it does not tell.
- No line is shared with another peripheral.

## The pads

CAN1 and CAN2 are alternate function 9 on the STM32F446, F429 and F469. A pad
the build's package does not bond does not compile. That an alternate function
carries the signal on that pad is the data sheet's word: nothing checks it.

## Errata

**The time-triggered mode is not supported**: no time stamp is available and
MCR.TTCM must stay clear, on every revision and with no workaround. The sheets
that say so are ES0182 2.13.1 (F405, F407, F415, F417), ES0206 2.13.1 (F427,
F429, F437, F439), ES0298 2.15.1 (F446), ES0321 2.15.1 (F469, F479) and ES0372
2.15.1 (F413, F423). On those parts `time_triggered_supported()` is false and
`options()` refuses the mode. The F412's sheet was not read, and there the
mode is taken.

## Not covered yet

The driver's own gaps are on the version's page
([../st/bxcan.md](../st/bxcan.md), "Not covered yet"). This family's:

**Driver gaps:**

- **CAN3's filter banks**: one row of `brio/stm32f4/device_tables.hpp`, when
  RM0430 is read.
- **The F412's errata sheet** for the time-triggered mode.
- **The debug freeze**: MCR.DBF is an option of the driver; the bits of
  DBGMCU_APB1_FZ that go with it are not written.

**Implemented but not bench-verified:**

- **The driver in this form, on any part.** The version's suite is
  `test_st_bxcan`; it is built for the NUCLEO-F446RE and for the STM32F469
  Discovery, on pads their tables of wires name (`test/st/nets_stm32f4.hpp`).
- **`Can<3>`** in every respect.
