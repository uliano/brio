# FD controller area network (STM32G4)

This page is for a programmer who needs a CAN or CAN FD node on an STM32G4.
The block is version 1 of ST's FDCAN, the one the STM32G0B1 and the STM32H5
carry too, and its driver is one for all of them, `brio/st/fdcan_v1.hpp`: how
to use it, what it promises and what the block does are in
[../st/fdcan_v1.md](../st/fdcan_v1.md). This page states what the STM32G4
decides around the block - which modules a part has, the clock that feeds
them, interrupt lines and pads - and `brio/stm32g4/fdcan.hpp` gives the
driver's types the names a program uses: `Fdcan<n>` the module,
`FdcanPad<sel>` a pad handed to it.

**Nothing of this page has run on silicon.** The driver is compiled over this
family's table on every device header (`brio check stm32g4`); no frame has been
sent by an STM32G4 under brio.

FDCAN2 up on a bus at 500 kbit/s, on two pads of the STM32G474CE:

```cpp
#include "board.hpp"
#include "stm32g4/fdcan.hpp"

using Can = brio::Fdcan<2>;
constexpr brio::FdcanConfig cfg{
    .nominal = *brio::fdcan_bit_timing_for(board::Clock::pclk1_hz, 500'000, 875),
    .standard_filters = 1,
};

bool can_up() {   // after the clock's init()
    brio::FdcanPad<brio::PinSel{'B', 12, brio::PinFunction::af9}>::claim_rx();   // FDCAN2_RX
    brio::FdcanPad<brio::PinSel{'B', 13, brio::PinFunction::af9}>::claim_tx();   // FDCAN2_TX
    Can::bus_clock(true);
    Can::reset();                                         // one reset for the three modules
    if (!Can::kernel_clock(brio::FdcanClock::pclk) || !Can::enter<cfg>()) {
        return false;
    }
    (void)Can::standard_filter(0, {brio::FdcanFilterType::classic,
                                   brio::FdcanFilterAction::store_fifo0, 0, 0});
    return Can::start();
}
```

**The kernel clock must be named**: the selector comes out of a reset on the
HSE, and with a source that does not run the module never leaves its
initialization state. `kernel_clock()` refuses one that is not running.

## Documents of record

- RM0440 Rev 9: chapter 44 (the block); 7.4.17 and 7.4.11 (the enable and the
  reset), 7.4.26 (RCC_CCIPR, the kernel clock); 14.3 and table 100 (the
  vectors).
- DS12288 Rev 6 (the STM32G474): table 12 (the pads of each package), table 13
  (the alternate functions).
- The device headers of `third_party/cmsis-device-g4/`: which part has which
  module, and the lines.

## The modules

| | FDCAN1 | FDCAN2 | FDCAN3 |
|---|---|---|---|
| On which parts | all | G471, G473, G474, G483, G484, G491, G4A1 | G473, G474, G483, G484 |
| Base address | 0x4000 6400 | 0x4000 6800 | 0x4000 6C00 |
| Message RAM | 0x4000 A400 | 0x4000 A750 | 0x4000 AAA0 |
| Clock gate and reset | RCC_APB1ENR1, RCC_APB1RSTR1 bit 25, one for all | the same bit | the same bit |
| Vectors, line 0 and line 1 | `FDCAN1_IT0_IRQHandler` 21, `FDCAN1_IT1_IRQHandler` 22 | `FDCAN2_IT0_IRQHandler` 86, `FDCAN2_IT1_IRQHandler` 87 | `FDCAN3_IT0_IRQHandler` 88, `FDCAN3_IT1_IRQHandler` 89 |

A module the device header does not declare does not compile
(`neg/fdcan_absent_instance.cpp`, `neg/fdcan_third_on_the_g491.cpp`). Each
vector is its module's alone.

## The kernel clock

One selector for the three modules, FDCANSEL in RCC_CCIPR (7.4.26):

| `FdcanClock` | Code | Source |
|---|---|---|
| `hse` | 0, after a reset | the crystal, where the clock task or the program runs it |
| `pllq` | 1 | the PLL's Q output, which this stratum's clock leaves off |
| `pclk` | 2 | PCLK1, always running |

**The time quanta clock must not be faster than PCLK1** (44.3.3). It is the
kernel clock divided by CKDIV, which `Fdcan<n>::clock_divider()` writes and
which divides by 1 after a reset. From `pclk` the rule always holds. From
`hse`, with a crystal faster than PCLK1, name a divider that brings it to PCLK1
or below, and compute the bit timing from the rate divided. The driver does
not check it.

At 170 MHz a bit of 500 kbit/s is 340 periods. `fdcan_bit_timing_for()` finds
68 quanta of 5 periods; a rate the clock does not divide to has no answer.

## The pads of the bench chip

The STM32G474CEU6's package, the UFQFPN48, bonds these (DS12288 tables 12 and
13):

| Signal | FDCAN1 (AF9) | FDCAN2 (AF9) | FDCAN3 (AF11) |
|---|---|---|---|
| receive | PA11, PB8 | PB5, PB12 | PA8, PB3 |
| transmit | PA12, PB9 | PB6, PB13 | PA15, PB4 |

- On the WeAct board PA11 and PA12 are the USB connector's and PB8 is the boot
  key's ([../boards/weact-g474ce.md](../boards/weact-g474ce.md)), so FDCAN1
  has no free pair there.
- PB3, PB4 and PA15 are debug port pads out of reset, and PB4 and PB6 carry a
  USB-C dead-battery pull-down, which every verb that configures the pad
  releases ([port.md](port.md)).
- A pad the build's package does not bond does not compile. That an alternate
  function number carries the signal on that pad is the data sheet's word:
  nothing checks it.

## Not covered yet

The driver's own gaps are on the version's page
([../st/fdcan_v1.md](../st/fdcan_v1.md), "Not covered yet"). This family's:

**Driver gaps:**

- **the PLL's Q output**: named, and refused until a program turns it on with
  the RCC's verbs.
- **the time quanta clock's ceiling, PCLK1**: stated above, checked by nothing.

**Implemented but not bench-verified:**

- **Everything**: every verb is compiled on the thirteen device headers and
  the STM32G474's eight packages (`test/family_stm32g4/fdcan.cpp`), and none
  has run. The version's suite, `test_st_fdcan_v1`, judges it on one board
  with no wire: it takes FDCAN3 on PB3 and PB4, and wants PB3 left free, which the
  board's table of wires keeps so (`test/st/nets_stm32g4.hpp`).
- **The errata**: ES0430's items have not been read for this block.
