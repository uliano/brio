# USB OTG, device mode (STM32F4)

The USB OTG cores of the STM32F4 are version 1 of ST's block, and their
driver and their document are the version's: **read
[../st/otg_v1.md](../st/otg_v1.md) first**, for what the silicon does, the
smallest use, a complete program, the types and verbs, the suite. This page
holds what the STM32F4 decides around a core: which parts have which, their
48 MHz, their pads and vectors, what a boot proves, and what was measured on
an STM32F411CE.

A program includes `stm32f4/usb.hpp` and writes `UsbFs`, the OTG_FS, or
`UsbHs`, the OTG_HS driven at full speed through a transceiver of its own; a
name exists only on the parts that have its core. The smallest use is the
version's, with this chip's vector:

```cpp
using Port = brio::UsbCdcPort<brio::UsbFs, P>;   // interface 0, notification IN 1, bulk pair 2
using Device = brio::UsbControlPlane<brio::UsbFs, P, SysClock, Descriptors, Port>;
extern "C" void OTG_FS_IRQHandler() { Device::isr_without_edges(); }
```

An excerpt: `P` is the platform ([platform.md](platform.md)), `SysClock` the
program's clock type, `Descriptors` what the device tells the host about
itself. What decides whether it works, beside the version's list:

- **The system clock is chosen for the USB.** The core's 48 MHz is the main
  PLL's Q output, which the same VCO feeds: 96 MHz from a 25 MHz crystal and
  168 MHz from an 8 MHz one give it, 100 and 180 MHz do not
  ([clock.md](clock.md)). `init<P>()` refuses at compile time a clock whose
  `usb_hz` is another (`neg/usb_clock_with_no_48_mhz_domain.cpp`), and a
  `DynamicClock`, whose every round stops the main PLL
  (`neg/usb_on_a_dynamic_clock.cpp`).
- **The two pads carry nothing else**: PA11 and PA12 for `UsbFs`, PB14 and
  PB15 for `UsbHs`. VBUS and ID are not asked for, so PA9, PA10, PB12 and
  PB13 stay free.
- **On the parts ES0206 2.2.14 names, PA12 is to be left unconnected** (some
  of the STM32F42x and F43x), and the erratum names the OTG_HS in full-speed
  mode as the way out: `UsbHs`.

## Documents of record

RM0383 chapter 22 (STM32F411), 6.1.2 and 6.3.18 (the power reset and
RCC_CSR), 5.4.2 (PWR_CSR.SBF), 24.1 (the unique ID); RM0090 chapters 34 and
35; RM0390 chapter 31; RM0386 chapter 35. The data sheets' alternate-function
tables for the pads: DS10314 table 9 (STM32F411), DS10693 table 11 (STM32F446),
the STM32F429's table 12. Errata: ES0287 2.12, ES0298 2.16, ES0206 2.14, 2.15
and 2.2.14. The driver's answer to the core's own is on the version's page.

Code: `stm32f4/usb.hpp`, the family's table of facts and the names, over
`stm32f4/device_tables.hpp`, which reads what each part has off its device
header. Family fixture: `test/family_stm32f4/usb.cpp` and the units that must
not compile, under `brio check stm32f4`. Test suite: the version's,
`test_st_otg_v1`.

## The instances

| | OTG_FS, `UsbFs` | OTG_HS, `UsbHs` |
|---|---|---|
| on which parts | all but the STM32F410 | all but the STM32F401, F410, F411, F412, F413 and F423 |
| base address | 0x5000 0000 | 0x4004 0000 |
| clock gate and reset | AHB2, bit 7 | AHB1, bit 29; the ULPI clock's two enables, bit 30 of AHB1ENR and of AHB1LPENR, kept cleared |
| bus clock | HCLK | HCLK |
| 48 MHz | the main PLL's Q output | the same |
| interrupt | `OTG_FS_IRQn` (67) | `OTG_HS_IRQn` (77) |
| pads, D- and D+ | PA11, PA12 at AF10 | PB14, PB15 at AF12 |
| FIFO RAM | 320 words | 1024 words |

A core a part has not got does not compile
(`neg/usb_high_speed_core_absent.cpp`, `neg/usb_no_controller_on_this_part.cpp`).

**Two revisions, by the device header.** GCCFG tells them apart: a header with
NOVBUSSENS is the first revision's, one with VBDEN the newer one's.

| | parts | endpoint numbers, zero counted: OTG_FS, OTG_HS |
|---|---|---|
| first | STM32F401, F405 to F417, F411, F427 to F439 | 4, 6 |
| newer | STM32F412, F413, F423, F446, F469, F479 | 6, 9 |

The figures are the device header's, `USB_OTG_FS_MAX_IN_ENDPOINTS` and
`USB_OTG_HS_MAX_IN_ENDPOINTS`, and those of the manuals read (RM0383 22.2.3,
RM0090 34.2.3 and 35.2.3, RM0390 table 221, RM0386 table 255); for the
STM32F412, F413 and F423 the header is the only source. A configuration
that names an endpoint past the part's does not compile
(`neg/usb_config_past_the_endpoints.cpp`).

**The ULPI clock in Sleep.** RM0090 asks that both enables of the OTG_HS's
ULPI clock be cleared when the core is used at full speed (6.3.10 and 6.3.15;
7.3.10 and 7.3.15 for the STM32F405 class), and the one for Sleep,
RCC_AHB1LPENR.OTGHSULPILPEN, is set at reset: a program that left it would
meet it at the first idle turn of its kernel, which is Sleep. `UsbHs` clears
both as it opens the core's clock and leaves them so when it closes it.
RM0390 and RM0386 describe the same two bits (6.3.10, 6.3.15) without that
sentence; the table does the same there, where `UsbHs` has no ULPI
transceiver to clock either. What the core does with the bit standing was
not measured; the suite's letter `u`, an echo with the processor asleep in
between, is what runs into it.

**The boot cause.** The device may raise its pull-up at once after a boot that
proves the line was down for the whole outage. `Reset::boot_cause()`
([reset.md](reset.md)) is read at the image's start, before any program code
can clear a flag: a power reset puts RCC_CSR back to PORRSTF, PINRSTF and
BORRSTF and nothing of before (6.3.18), so a warm flag beside them names a
reset after the supply event; a Standby's exit reads the same and leaves
PWR_CSR.SBF standing (5.4.2), warm; and a two-word mark in `.noinit` tells a
power-on from a pin reset after one, which adds no flag of its own.

**A Stop** turns the PLL off, and the bus with it: the device holds the sleep
ceiling at `light`, Sleep, while it is attached.

## The cost

Measured on an STM32F411CE at 96 MHz against a Linux host (cdc-acm bound to
the port), with the driver this version's was made from; the version's has
not run on a chip. The copy into the FIFO is the same in both: four
instructions a 32-bit word, a load, a store, a compare and one taken branch.
Ten runs, each stream judged whole by its reader:

- device to host: 960 KB/s in every run, 699 cycles an entry of the
  vector and one entry a packet (45 010 entries for 45 008 or 45 009
  packets), FIFO waits 0, and of some 45 000 IN completions one a run
  found an IN token met by an empty FIFO (ITTXFE): the host does not ask
  between a completion and the next packet's push, so the rate - fifteen
  packets of 64 bytes a millisecond - is the host's pace, not this
  endpoint's one packet in flight;
- host to device: 958 or 959 KB/s, 786 cycles an entry and 884 a packet
  (33 702 to 33 735 entries for 29 958 to 29 987 packets: the completion
  words and XFRCs that land after the pass that took their packets);
- thirty-two writes from idle a run, no guard taken: the write alone 270
  cycles (319 at the most of the first run), the pass its pend raised 567
  to 599, every window holding its pass;
- the attach's bring-up, the minimum detach over: 34 429 or 34 430 us
  from the post to the reply, all of it inside the device's dispatch. The
  spin is 300 001 turns of eleven cycles (eight NOPs, the decrement and a
  taken branch of two), 34 375 us at 96 MHz: some 55 us is the rest of the
  bring-up. Every other active object waits that long at each attach;
- the device's worst answer 0 or 1 tick of 1 ms;
- endpoint zero's hand-over, 64 masked runs of each path, ten times: a
  window of 1531 ns alone and 2260 ns under four copies on DMA2, against the
  2410 ns before the host's next token
  ([../st/otg_v1.md](../st/otg_v1.md), "Endpoint zero at a setup packet").

The version's suite prints, in its letter `h`, what the driver's verbs cost on
the chip it runs on, endpoint zero's hand-over among them, and judges none of
it; the rates and the bring-up are measured with a CDC port.

## Bench findings

Facts of the silicon, measured on the STM32F411CE against a Linux host, which
the driver's code and the core's model answer:

- THE ADDRESS MUST BE IN DCFG BEFORE THE STATUS STAGE. With the address
  written after the status stage of SET_ADDRESS - chapter 9's order - the
  host takes the status, asks its next question at the new address and is
  answered by nobody: seven bus resets and "device descriptor read/8,
  error -32" from the kernel, every attempt. With DCFG written before the
  status packet, 22.17.5's order, the same host enumerates the device.
- STUPCNT IS NOT RESTORED BY THE CORE. It counts down one per SETUP
  packet, and a control transfer whose whole answer is a status IN
  (SET_ADDRESS, SET_CONFIGURATION) never touches DOEPTSIZ0. The vector tops
  it up at every setup packet, which is also what the hand-over reads it
  against.
- THE SUSPEND CONDITION IS AN IDLE BUS THE DEVICE IS ATTACHED TO: with the
  soft disconnect set, 200 ms of a silent bus raise no early suspend and
  no SUSPSTS. Attached and not yet noticed by the host, SUSPSTS comes up
  6007 us after the pull-up rises - the chapter's three milliseconds to
  the early suspend and three more to the suspend - and goes down 130 to
  180 ms later when the host resets the bus.
- A BUS RESET ENDS A SUSPEND WITH NO RESUME INTERRUPT: the device suspended
  6005 us after the raise, and the host's bus reset ended it with no WKUPINT
  (the resume signalling's flag, 22.16.2) - resumes 0, resets 2.
- THE CLOCK GATING of 22.8: with the bus suspended, STPPCLK and GATEHCLK
  set, PCGCCTL.PHYSUSP comes up within 1 us; ungated, the host enumerates
  the device as usual. Gated while merely detached, PHYSUSP never comes
  up - the PHY suspends for a suspended bus, not for an absent one.
- A RELEASE UNGATES: the clocks gated in the attach window (suspended,
  PCGCCTL 0x13) and left so, the detach reads PCGCCTL 0 - both gate bits
  clear - and the next attach enumerates; ten runs of ten. In that window no
  endpoint but zero is enabled, so the release's disabling waits are not
  reached under the gate.
- THE START-OF-FRAME counter: 100 frames in 100001 us.
- WITHOUT THE GLOBAL OUT NAK THE OUT ENDPOINT NEVER DISABLES (EPDIS and
  SNAK written alone): the 200 000 polls of the disable ran out with EPENA
  standing, and after the host configured the port again the endpoint's
  transfer stayed unprogrammed, so the port took no byte; a bus reset's
  release held the vector 18.8 ms the same way.
- THE GLOBAL OUT NAK NEVER TOOK EFFECT WITH THE PULL-UP DOWN (a release
  after the soft disconnect under a running echo, five runs of ten): two
  or three waits at their bound, the last always the bulk OUT's EPDISD with
  DOEPCTL reading EPENA, EPDIS and NAKSTS set, DOEPINT 0, the receive FIFO
  empty and GONAKEFF clear - the NAK pattern never written. Hence the
  release before the soft disconnect.
- A CONTROL ANSWER LEFT IN FIFO 0 ANSWERS THE NEXT REQUEST (the core's
  line masked 10 ms in every 20, nothing withdrawing it): a GET_DESCRIPTOR
  with a 2 ms time-out timed out, and the host's next request, for string
  descriptor 2, came back as the device descriptor's eighteen bytes.
- THE HOST MISSES A SHORT DETACH right after it has configured the device:
  on a front-panel port of an AMD 500-series controller, a pull-up down
  for 200 ms some 40 ms after the configuration brought no bus reset in
  eight of nine runs; a second later each of ten was seen.
- THE PORT ON THE HOST'S SIDE: on that same front-panel port the rates
  each way were a quarter of those through a USB hub, no byte lost; the
  cause - the schedule of that port's controller for a full-speed device,
  or something only that port shows - is not established.
- A HOST-SIDE TRAP, not the device's: on a Linux desktop ModemManager
  probes a new CDC ACM port that declares the AT-commands protocol, so the
  first line a terminal sends may land behind a probe's leftovers - send
  an empty line first.

## Not covered yet

Driver gaps of this chip (the core's are on
[the version's page](../st/otg_v1.md)):

- A second source for the 48 MHz (the STM32F412's, F413's, F446's, F469's
  and F479's CK48MSEL, which can take it from another PLL and so leaves the
  system clock free): the family's `Clock` type runs the main PLL alone.
- The wake-up lines of the cores (EXTI 18 and 20,
  [exti.md](exti.md)), which would end a Stop at a resume: a Stop takes the
  48 MHz away, so the device never lets the chip into one.
- VBUS and ID on their pads: no program here asks for them.

Compiled and not run on a chip, each with what would measure it:

- **The driver in this form**, on any part: the suite, on the boards its
  desk names, a BlackPill STM32F411CE (the OTG_FS of the first revision), a
  32F469IDISCOVERY (the OTG_FS of the newer one) and a 32F429IDISCOVERY (the
  OTG_HS).
- **The newer revision and the OTG_HS in any form**: no driver of this
  repository has run on either. The same suite, on the last two boards.
- **The boot cause's cold reading** and the first raise at once after a power
  cycle: the host's log of the time from the cable to the first bus reset.
