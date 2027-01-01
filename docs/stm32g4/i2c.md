# I2C (STM32G4)

This page is for a programmer who needs an I2C bus on an STM32G4. The block is
version 2 of ST's I2C, the one the STM32G0 carries too, and its driver is one
for every family that has it, `brio/st/i2c_v2.hpp`: how to use it, what it
promises and what the block does are in [../st/i2c_v2.md](../st/i2c_v2.md).
This page states what the STM32G4 decides around the block - which instances a
part has, their clocks, interrupt lines, DMA requests, pads and drive - and
`brio/stm32g4/i2c.hpp` gives the driver's types the names a program uses:
`I2c<n>` the instance, `I2cHost<n, pins, TxEngine, RxEngine>` the host,
`I2cClient<n, pins>` the client, `I2cPins` the pads.

**Nothing of this page has run on silicon.** The driver is compiled over this
family's table on every device header (`brio check stm32g4`); no STM32G4 has
driven an I2C bus under brio.

A host on I2C1, whose bus keeps its rate whatever the core does (an excerpt:
`P` is the platform and `clock` the program's clock object):

```cpp
constexpr brio::I2cPins bus_pins{
    .scl = {'A', 15, brio::PinFunction::af4},   // I2C1_SCL (DS12288 table 13)
    .sda = {'B', 7, brio::PinFunction::af4},    // I2C1_SDA
};
using Bus = brio::I2cHost<1, bus_pins>;
using Arb = brio::I2cBus<Bus, P, 4, brio::BusPassThrough, brio::ticks_from_ms<P>(20)>;

extern "C" void I2C1_EV_IRQHandler() {
    if (Bus::isr()) { brio::post<Arb>(brio::TransferDone{Bus::status()}); }
}
extern "C" void I2C1_ER_IRQHandler() {
    if (Bus::error_isr()) { brio::post<Arb>(brio::TransferDone{Bus::status()}); }
}

// in main(), after the clock task's init():
if (!Bus::init(clock, brio::I2cClock::hsi16)) {
    // the HSI16 is not running: there is no bus
}
```

A host written as above has no engines: a request runs on the interrupt, and
one that names `I2cEngine::dma` is refused (`i2c_rejected`, nothing on the
wire). With `DmaTxEngine<1, 1>` and `DmaRxEngine<1, 2>` as its last two
parameters it moves such a request on DMA1's channels 1 and 2, whose vectors
call `Bus::dma_isr()` ([dma.md](dma.md)). Any two channels serve any instance:
the DMAMUX joins them to the instance's two requests, which the driver takes
from the table below. How the engines are used is on the version's page
([../st/i2c_v2.md](../st/i2c_v2.md), "How to use it").

## Documents of record

- RM0440 Rev 9: chapter 39 (I2C; 39.3 and table 352 the instances' features);
  7.4.17 and 7.4.18 (the clock gates), 7.4.26 and 7.4.30 (RCC_CCIPR and
  RCC_CCIPR2, the kernel clocks); 10.2.2 (SYSCFG_CFGR1, the drive); 13.3.2 and
  table 93 (the DMAMUX requests); 14.3 (the vectors); 15.5.1, 15.5.7 and table
  101 (the EXTI's lines). The driver's comments cite RM0444's chapter 32, which
  is the same chapter.
- DS12288 Rev 6 (the STM32G474): table 13 (the alternate functions), table 88
  (the analog filter's delay).
- The device headers of `third_party/cmsis-device-g4/`: which part has which
  instance, and the lines.

The errata sheet's I2C items were not read. The driver applies the kernel clock
floors and the answers to the errata of the other families that carry the block
([../st/i2c_v2.md](../st/i2c_v2.md), "The errata"), which cost a program
nothing but the refusal of a speed below its floor.

## The instances

| | I2C1 | I2C2 | I2C3 | I2C4 |
|---|---|---|---|---|
| on which parts | all | all | all but the STM32G411 | STM32G471, G473, G474, G483, G484 |
| clock gate | APB1ENR1 | APB1ENR1 | APB1ENR1 | APB1ENR2 |
| kernel clock's field | RCC_CCIPR | RCC_CCIPR | RCC_CCIPR | RCC_CCIPR2 |
| DMAMUX requests, receive and transmit | 16, 17 | 18, 19 | 20, 21 | 22, 23 |

Every instance has every feature of the block: the independent clock, the SMBus
half and the wake from Stop (table 352). Each has two interrupt lines, the
events' and the errors', shared with nothing.

**The kernel clock** is `I2cClock::pclk`, the default, `sysclk` or `hsi16`. The
clock tasks hold every prescaler at 1, so the first two run at the core's rate
and move with it. Above 204.8 MHz no kernel clock makes 100 kHz against the
standard's slowest edges (the setup delay's field runs out), and `init()` refuses
it unless it is told the bus's own. The HSI16 stands still, makes 100 and
400 kHz and refuses 1 MHz, and is the only one a wake from Stop accepts
(39.4.16).

**The wake's EXTI line** is a direct one and unmasked out of reset (15.5.1,
15.5.7), so there is nothing to write for it.

## The pads

The alternate function numbers are the data sheet's; nothing in the code checks
them. The version's suite takes I2C1 and I2C2, all AF4, on the nets `scl` and `sda`
of the table of the WeAct STM32G474CE (`test/st/nets_stm32g4.hpp`;
[../boards/weact-g474ce.md](../boards/weact-g474ce.md)).
A pad the package does not bond does not compile. The analog filter's delay is 50 to
90 ns (DS12288 table 88). The **20 mA drive** is SYSCFG_CFGR1's (10.2.2), one
bit for an instance's pads, whichever they are.

## Not covered yet

The driver's own gaps are on the version's page
([../st/i2c_v2.md](../st/i2c_v2.md), "Not covered yet"). This family's:

- **No check of the alternate function.**

Implemented, not bench-verified:

- **All of it.** The version's suite, `test_st_i2c_v2`, builds for the
  STM32G474CE and wants those two nets. Its host's
  engines are DMA1's channels 1 and 2.
