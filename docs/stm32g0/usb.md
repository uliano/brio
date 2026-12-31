# USB device (STM32G0)

The USB full-speed device of the STM32G0B1 and G0C1 is version 4 of ST's
block, and its driver and its document are the version's: **read
[../st/usb_v4.md](../st/usb_v4.md) first**, for what the silicon does, the
smallest use, a complete program, the types and verbs, the suite. This page
holds what the STM32G0 decides around the block: on which parts it is, its
48 MHz, its supply, its pads and its vector, and what a Cortex-M0+ changes.

**No STM32G0 has run it.** The driver compiles for every part, and the suite
passes on the block's model; what only a chip can answer is listed under
"Not covered yet".

A program includes `stm32g0/usb.hpp` and writes `Usb`. The smallest use is
the version's, with this chip's vector:

```cpp
using Port = brio::UsbCdcPort<brio::Usb, P, 0, 1, 2, 256, 256, 3>;   // bulk OUT 2, bulk IN 3
using Device = brio::UsbControlPlane<brio::Usb, P, SysClock, Descriptors, Port>;
extern "C" void USB_UCPD1_2_IRQHandler() { Device::isr_without_edges(); }
```

An excerpt: `P` is the platform ([platform.md](platform.md)), `SysClock` the
program's clock type, `Descriptors` what the device tells the host about
itself. No crystal is needed and the system clock keeps its own rate. What
decides whether it works, beside the version's list:

- **PCLK at 12 MHz or more** (37.5.2's note): `init()` refuses a slower
  clock at compile time (`neg/usb_bus_below_12mhz.cpp`).
- **The vector is shared.** USB, UCPD1 and UCPD2 have one interrupt line; a
  program that uses a USB Type-C controller too calls its body in the same
  handler.
- **PA11 and PA12 carry nothing else**, and SYSCFG_CFGR1's PA11_RMP and
  PA12_RMP stay at zero, their reset value: set, they turn the two pins into
  PA9 and PA10 (8.1.1).
- **The first attach after every boot takes 100 ms**, the least time the
  pull-up stays down between two attaches: this chip cannot tell the device
  that a boot was a power-on ("The boot cause", below).

## Documents of record

RM0444 Rev 6: chapter 37 (the block), 37.3 (the parts that have it),
2.1 (the bus matrix), 2.2.2 table 6 (the addresses), 4.4.2 (PWR_CR2 and the supply of the pads),
5.4.11 and 5.4.15 (the reset and the clock enable), 5.4.22 (RCC_CCIPR2.USBSEL),
8.1.1 (the remap of the two pins), 12.3 table 61 (the interrupt line), chapter 6 (the CRS). DS13560 Rev 5:
table 12 (the pads' additional functions), table 79 (the transceiver's
supply and start-up time). ES0548 Rev 3 has no item on the USB. The core's
instruction times: ARM DDI 0484C table 3-1.

Code: `stm32g0/usb.hpp`, the family's table of facts and the names, over
`stm32g0/device_tables.hpp`, which reads what each part has off its device
header. Family fixture: `test/family_stm32g0/usb.cpp` and the units that
must not compile, under `brio check stm32g0`. Test suite: the version's,
`test_st_usb_v4`.

## The instance

| | |
|---|---|
| on which parts | STM32G0B1, STM32G0C1; the STM32G0B0 has the block and neither an HSI48 nor a CRS, and the driver is refused on it as on the parts without the block (`neg/usb_absent.cpp`) |
| base address | 0x4000 5C00, the packet memory at 0x4000 9800 |
| clock gate and reset | APBENR1.USBEN, APBRSTR1.USBRST, bit 13 |
| bus clock | PCLK, which runs at HCLK, the APB prescaler being kept at 1 |
| 48 MHz | RCC_CCIPR2.USBSEL: 00 the HSI48, its reset value |
| interrupt | `USB_UCPD1_2_IRQn` (8), shared with UCPD1 and UCPD2 |
| pads | PA11 (D-), PA12 (D+), additional functions, the pads in analog mode |

**The 48 MHz** is the HSI48 trimmed to the host's frames by the clock
recovery system ([crs.md](crs.md)), which `init()` starts and `release()`
stops; the HSI48 itself stays on, since the RNG may run on it
(`Rcc::hsi48_enable(false)` turns it off). USBSEL's other codes, the HSE and
PLLQCLK, have no name: this family's `Clock` type runs no PLL output but the
system clock's.

**The supply.** The transceiver is supplied by VDDIO2, 3.0 to 3.6 V (DS13560
table 79), which is a pin of its own on the larger packages and VDD on the
others. PWR_CR2 isolates the pads VDDIO2 feeds until a program writes
otherwise. `init()` writes PVM_VDDIO2 to 110, the pads let through with no
watch on the voltage. The manual (4.4.2) describes the three bits as one
field with that code; ST's device header names them one by one, PVMEN_USB,
IOSV and USV, the last "VDD USB supply valid": 110 is the code that sets
both the header's bits that validate a supply. No chip has confirmed it.

**The boot cause.** The reset flags stay in RCC_CSR until a program clears
them, and nothing records that a program did ([reset.md](reset.md)), so a
power-on cannot be proven. The table answers `other` for every boot, the
line is never taken for cold, and the first attach waits the 100 ms.

**The packet memory's settling.** The 800 ns the driver waits before it reads
a received packet are an erratum of the STM32H5's sheets, and ES0548 does not
list it. The block is the same design, so the wait is kept until a run on
this chip shows that it is not needed.

## What a Cortex-M0+ changes

**No cycle counter.** The settling is a counted loop, three cycles a turn,
and lasts its whole time from where it stands: 52 cycles at 64 MHz a
received packet. On an STM32H5 the store that clears the flag falls inside
the wait. A configuration set again while its endpoints were enabled waits
the whole 62 us of the drain at the first claim, 3968 cycles at 64 MHz,
even when they have passed already.

**No unaligned load.** The copy into the packet memory takes a word at a time
from a buffer on a word boundary and builds each word from bytes from any
other. The CDC port's ring hands over what it has, so a program that writes
odd lengths pays the slower one.

**The hand-over's window.** Endpoint zero's hand-over is safe against a setup
packet that lands inside it while its window is shorter than 2410 ns
([../st/usb_v4.md](../st/usb_v4.md), "Endpoint zero at a setup packet"), 154
cycles at 64 MHz. Counted in the release listing for the STM32G0B1, from the
first CHEP0R read to the corrective store on the longest path, it is about
70 cycles, two for each load and store and none added for the APB bridge,
which was not measured. By that count the window is closed from about 29 MHz
up with the core alone on its buses. Beside a DMA the bus matrix serves the
two in turn (2.1, round robin), so a channel that always has a request takes
every other access and doubles the window at the worst: some 140 cycles,
still under the limit at 64 MHz.

## Not covered yet

Driver gaps of this chip (the block's are on
[the version's page](../st/usb_v4.md)):

- The 48 MHz from a crystal, through the HSE or a PLL output: it wants a
  second PLL output in the family's `Clock` type.
- The STM32G0B0, for the same reason.
- A supply monitor on VDDIO2: `init()` lets the pads through and does not
  look; a board whose VDDIO2 is absent never enumerates, and nothing says
  so.
- The two USB Type-C controllers (UCPD1, UCPD2), which share the vector.

Compiled and not run on a chip, each with what would measure it:

- **All of it**: the suite, on an STM32G0B1 with a USB connector and its
  console on a second cable.
- **PWR_CR2's code**: an enumeration.
- **The settling**: the suite's bulk letters over an image whose table says
  0 ns.
- **The window's cycles and the vector's**: the suite's letter `h` prints
  them.
