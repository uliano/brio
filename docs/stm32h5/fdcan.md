# FD controller area network (STM32H5)

This page is for a programmer who needs a CAN or CAN FD node on an STM32H5.
The block is version 1 of ST's FDCAN, the one the STM32G0B1 and the STM32G4
carry too, and its driver is one for all of them, `brio/st/fdcan_v1.hpp`: how
to use it, what it promises and what the block does are in
[../st/fdcan_v1.md](../st/fdcan_v1.md). This page states what the STM32H5
decides around the block - which modules a part has, the clock that feeds
them, interrupt lines and pads - and `brio/stm32h5/fdcan.hpp` gives the
driver's types the names a program uses: `Fdcan<n>` the module,
`FdcanPad<sel>` a pad handed to it.

**Nothing of this page has run on silicon.** The driver is compiled over this
family's table on every device header (`brio check stm32h5`); no frame has been
sent by an STM32H5 under brio.

FDCAN1 up on a bus at 500 kbit/s from the board's crystal:

```cpp
#include "board.hpp"
#include "stm32h5/fdcan.hpp"

using Can = brio::Fdcan<1>;
constexpr auto source = brio::FdcanClock::hse;
constexpr brio::FdcanConfig cfg{
    .nominal = *brio::fdcan_bit_timing_for(brio::fdcan_kernel_hz<board::Clock>(source), 500'000, 875),
    .standard_filters = 1,
};

bool can_up() {   // after the clock's init()
    brio::FdcanPad<brio::PinSel{'B', 8, brio::PinFunction::af9}>::claim_rx();   // FDCAN1_RX
    brio::FdcanPad<brio::PinSel{'B', 7, brio::PinFunction::af9}>::claim_tx();   // FDCAN1_TX
    Can::bus_clock(true);
    Can::reset();                                    // one reset for every module
    if (!Can::kernel_clock(source) || !Can::enter<cfg>()) {
        return false;
    }
    (void)Can::standard_filter(0, {brio::FdcanFilterType::classic,
                                   brio::FdcanFilterAction::store_fifo0, 0, 0});
    return Can::start();
}
```

**The kernel clock is never the APB's**: it is the HSE, or a PLL output the
program's clock declares ("The kernel clock" below).

## Documents of record

- RM0481 Rev 5: chapter 60 (the block); 11.8.30 and 11.8.23 (the enable and
  the reset), 11.8.44 (RCC_CCIPR5, the kernel clock); tables 152 to 154 (the
  vectors).
- DS14540 Rev 3 (the STM32H523): table 15 (the alternate functions AF8 to
  AF15), table 20 (the kernel clock's ceiling).
- ES0621 Rev 3 (STM32H523 and H533), 2.18.1, 2.18.2 and 2.2.19; ES0683 Rev 1
  (STM32H543 and H553), 2.15.1, 2.15.2 and 2.2.11.
- The device headers of `third_party/cmsis-device-h5/`: which part has which
  module, and the lines.

## The modules

| | FDCAN1 | FDCAN2 |
|---|---|---|
| On which parts | every part of RM0481 | all of them but the STM32H562 |
| Base address | 0x4000 A400 | 0x4000 A800 |
| Message RAM | 0x4000 AC00 | 0x4000 AF50 |
| Clock gate and reset | RCC_APB1HENR, RCC_APB1HRSTR bit 9, for both | the same bit |
| Vectors, line 0 and line 1 | `FDCAN1_IT0_IRQHandler` 39, `FDCAN1_IT1_IRQHandler` 40 | `FDCAN2_IT0_IRQHandler` 109, `FDCAN2_IT1_IRQHandler` 110 |

The parts of RM0481 are the STM32H523, H533, H543, H553, H562, H563 and H573.
On another part, whose manual was not read, `Fdcan<n>` does not compile
(`neg/fdcan_manual_unread.cpp`), nor does a module the device header does not
declare (`neg/fdcan_absent_instance.cpp`). Each vector is its module's alone.

## The kernel clock

One selector for both modules, FDCANSEL in RCC_CCIPR5 (11.8.44):

| `FdcanClock` | Code | Source |
|---|---|---|
| `hse` | 0, after a reset | the crystal or the clock on its pad |
| `pll1_q` | 1 | PLL1's Q output, where the program's clock declares it |
| `pll2_q` | 2 | PLL2's Q output, the same |

The fourth code stops the clock and has no name. `kernel_clock()` refuses a
source that is not running, and `fdcan_kernel_hz<Clock>(source)` is its rate at
compile time, 0 for one the clock task does not run.

**From a crystal of 8 MHz** a bit of 1 Mbit/s is 8 quanta and the data phase
of CAN FD reaches 2 Mbit/s, 4 quanta, the least the block takes. A faster data
rate wants a PLL output:

```cpp
using Clock = brio::Clock<brio::ClockSource::pll_hse, 250'000'000, 8'000'000,
                          brio::HseMode::crystal, brio::PllOutputs{.pll2_q = 80'000'000}>;
static_assert(brio::fdcan_kernel_hz<Clock>(brio::FdcanClock::pll2_q) == 80'000'000);
```

**The time quanta clock must not be faster than PCLK1** (60.3.3), which is the
core's clock in brio. It is the kernel clock divided by CKDIV, which
`Fdcan<n>::clock_divider()` writes and which divides by 1 after a reset. The
80 MHz above are right beside a core at 250 MHz and wrong beside one at 48:
there CKDIV has to divide by 2 at least, and the bit timing is computed from
the 40 MHz that are left. `fdcan_kernel_hz<Clock>(source, divider)` answers 0
for a source that the divider named, or 1 when none is, leaves faster than
PCLK1 at any rate of the clock, and no bit timing comes out of 0. It answers
for constants: `kernel_clock()` and `clock_divider()` do not look.

The kernel clock's own ceiling is 250, 200, 150 or 100 MHz from the highest
voltage scale to the lowest (DS14540 table 20, for the STM32H523). The driver
does not check it.

## The pads

Every signal is **AF9**. On the STM32H523 (DS14540 table 15), those a package
of 48 pads can bond:

| Signal | FDCAN1 | FDCAN2 |
|---|---|---|
| receive | PA11, PB8 | PA0, PB5, PB12 |
| transmit | PA12, PB7, PB9 | PA10, PB3, PB6, PB13 |

PA11 and PA12 are the USB connector's on the WeAct boards. A pad the build's
package does not bond does not compile (`neg/fdcan_pad_unbonded.cpp`). That an
alternate function number carries the signal on that pad is the data sheet's
word: nothing checks it.

## Two security worlds

On a part with TrustZone enabled the two modules' message RAM is one stretch
whose security boundary does not fall between them (ES0621 2.2.19, ES0683
2.2.11): give both modules the same security level. brio runs with TrustZone
off, where the item does not arise.

## Not covered yet

The driver's own gaps are on the version's page
([../st/fdcan_v1.md](../st/fdcan_v1.md), "Not covered yet"). This family's:

**Driver gaps:**

- **the kernel clock's ceiling**: stated above, checked by nothing.
- **the time quanta clock's ceiling, PCLK1**: checked at compile time in
  `fdcan_kernel_hz()` alone, and only for the divider the program names there.

**Implemented but not bench-verified:**

- **Everything**: every verb is compiled on every device header
  (`test/family_stm32h5/fdcan.cpp`), and none has run. The version's suite,
  `test_st_fdcan_v1`, judges it on one board with no wire: it takes FDCAN1 on
  PB8 and PB7 with the crystal as its clock, and wants PB8 left free.
- **The STM32H562's own documents**: its errata sheet, ES0565, has not been
  read for this block, and the pads were read from the STM32H523's data sheet.
