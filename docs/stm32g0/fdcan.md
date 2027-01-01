# FD controller area network (STM32G0)

The STM32G0's FDCAN is version 1 of ST's block, and its driver and its
document are the version's: **read [../st/fdcan_v1.md](../st/fdcan_v1.md)
first**, for what the silicon does, the types and verbs, the examples and the
bench findings, which were measured on this family. This page holds what the
STM32G0 decides around the block: which parts have it, its clock, its
interrupt lines and its pads.

A program includes `stm32g0/fdcan.hpp` and writes `Fdcan<n>` and
`FdcanPad<sel>`. Two facts of this page decide whether it works: the two
interrupt lines are shared with TIM16 and TIM17, and the pads are named with
the alternate function number of the data sheet, which nothing in the code can
check.

## Documents of record

RM0444 Rev 6: chapter 36 (the block), the enable and the reset (5.4.15,
5.4.11), the kernel clock's selector (5.4.22), the interrupt table (12.3,
table 61). DS13560 Rev 5 (STM32G0B1) tables 14, 15, 17 and 18 for the pads.
Errata: ES0548 Rev 3, 2.13.1 and 2.13.2, on the version's page.

Code: `stm32g0/fdcan.hpp`, the family's table of facts and the names, over
`stm32g0/device_tables.hpp`, which reads what each part has off its device
header. Family fixture: `test/family_stm32g0/fdcan.cpp` and the units that
must not compile, under `brio check stm32g0`. Test suite: the version's, as
the application `test_st_fdcan_v1`.

## The modules

| | FDCAN1 | FDCAN2 |
|---|---|---|
| on which parts | STM32G0B1, STM32G0C1 | the same |
| base address | 0x4000 6400 | 0x4000 6800 |
| message RAM | 0x4000 B400 | 0x4000 B750 |
| clock gate and reset | APBENR1, APBRSTR1 bit 12, for both | the same bit |
| interrupt line 0 | `TIM16_FDCAN_IT0_IRQn` (21) | the same vector |
| interrupt line 1 | `TIM17_FDCAN_IT1_IRQn` (22) | the same vector |

**On every other part of the family the block is missing**: their device
headers declare no base, and `Fdcan<n>` does not compile. The protocol's
arithmetic - the bit timing, the length coding, the frame's words - does.

**The kernel clock is PCLK**, which runs at HCLK, the APB prescaler being kept
at 1: `kernel_clock(FdcanClock::pclk)`, the selector's reset value. The
selector's other codes are the PLL's Q output and the HSE. This stratum's
clock starts neither, so `kernel_clock()` refuses them. The rule that the
quantum's clock be no faster than the APB's (36.3.3) holds by construction: PCLK
is the only source and CKDIV only divides it.

**Each vector serves two modules and a timer**, so a handler calls every body
that can be on the line, and each answers for its own:

```cpp
extern "C" void TIM16_FDCAN_IT0_IRQHandler() {
    const uint32_t a = brio::Fdcan<1>::isr0();
    const uint32_t b = brio::Fdcan<2>::isr0();
    // ... then what `a` and `b` say, and TIM16's own body where the program runs it
}
```

An excerpt: `a` and `b` are the flags each module had for this line, which the
handler reads next.

## The pads

Every FDCAN signal of the STM32G0B1 is **AF3**.

| Signal | Pads (DS13560 tables 14, 15, 17, 18) |
|---|---|
| FDCAN1_RX | PA11, PB8, PC4, PD0, PD12 |
| FDCAN1_TX | PA12, PB9, PC5, PD1, PD13 |
| FDCAN2_RX | PB0, PB5, PB12, PC2, PD14 |
| FDCAN2_TX | PB1, PB6, PB13, PC3, PD15 |

PC4 and PC5 are the pads the findings of the version's page were measured on.
The LQFP48 bonds neither, and of port D the LQFP64 bonds PD0 and PD1 alone
([port.md](port.md)). PD0 is also a USB-C line, UCPD2's CC1, and comes out of
a power-on with a pull-down that every pin verb releases when it configures
the pad.

## Through a Stop

The registers and the message RAM keep every bit through a Stop 1: measured on
the STM32G0B1. The block does nothing meanwhile and wakes nothing (table 27).

## Not covered yet

The driver's own gaps are on the version's page
([../st/fdcan_v1.md](../st/fdcan_v1.md), "Not covered yet"). This family's:

**Driver gaps:**

- **the PLL's Q output and the HSE as kernel clocks**: `stm32g0/clock.hpp`
  starts neither.

**Implemented but not bench-verified:**

- **the version's suite, on any STM32G0**: it has run on the block's model
  alone. It needs no wire, only its receive pad left free, which the board's table of
  wires keeps so (`test/st/nets_stm32g0.hpp`: PD0, its transmit pad PD1).
- **the pads but PC4, PC5, PB8 and PB9**: compile only.
- **the two vectors shared with a running TIM16 or TIM17**, with this form of
  the driver.
