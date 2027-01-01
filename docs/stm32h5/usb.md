# USB device (STM32H5)

The STM32H5's USB full-speed device is version 4 of ST's block, and its
driver and its document are the version's: **read
[../st/usb_v4.md](../st/usb_v4.md) first**, for what the silicon does, the
smallest use and the complete program (written for this chip), the types and
verbs, the suite. This page holds what the STM32H5 decides around the block:
on which parts it is, where its 48 MHz comes from, its supply, its pads and
its vector, its erratum, what it costs at this chip's clocks, and what was
measured on the bench.

A program includes `stm32h5/usb.hpp` and writes `Usb`, or
`UsbOn<UsbKernel::pll3_q>`, and binds `USB_DRD_FS_IRQHandler`. Its 48 MHz
comes by default from the internal HSI48 oscillator trimmed to the host's
frames (the start-of-frame packet a host sends every millisecond) by the
clock recovery system, [crs.md](crs.md): no crystal is needed and the system
clock keeps its own rate. A board with a crystal may take it from a PLL
instead - PLL3's Q output, or PLL1's beside a system clock that shares a VCO
with 48 MHz - and leave the HSI48 and the CRS off. Which to take beside a
crystal: the HSI48 needs no PLL output and leaves every PLL free; a PLL asks
nothing of the host's frames and comes back by itself after a Stop ("After a
Stop", below), where the HSI48 waits for the program. Both were clean on the
bench.

What this chip adds to what decides correctness:

- **On the HSI48, an STM32H562, H563 or H523.** The block, with its
  2048-byte packet memory, is on every part RM0481 covers (61.2), and on
  the HSI48 its 48 MHz is trimmed by the CRS, whose tolerance limit is
  derived from the HSI48's trimming step - a data-sheet figure read for
  those three parts alone (DS14258 table 44, DS14540 table 42, the same
  step; [crs.md](crs.md)). `init<P>()` refuses the HSI48 on every other
  part at compile time, naming that reason (`neg/usb_crs_unread.cpp`, on
  the H573 and the H533).
- **On a PLL, the crystal.** `UsbOn<UsbKernel::pll3_q>` (or `pll1_q`;
  `usb_pll2_q<>` on the H543/H553, which have no PLL3) takes the 48 MHz
  from a PLL output the program's `Clock` type runs (`PllOutputs`,
  [clock.md](clock.md)), and its `init<P>()` refuses at compile time a
  rate other than exactly 48 MHz (RM0481 61.4.3) and a PLL whose root is
  not the HSE: full speed allows the data rate 0.25 % (2500 ppm, the USB
  2.0 specification's 7.1.11; [crs.md](crs.md) quotes the same figure),
  nothing trims a PLL, and the HSI is within 0.47 % at 30 C with a drift
  of -2..+1 % over -40..130 C (DS14258 table 45), the CSI within 1 % with
  -11..+7.5 % (table 46; [clock.md](clock.md) has the whole of both)
  (`neg/usb_pll_on_hsi.cpp`, `usb_pll_on_csi.cpp`, `usb_pll_not_48mhz.cpp`).
  On that path the CRS is not started and the HSI48 not touched.

## Documents of record

**RM0481** ch. 61 (the block, the version's page), ch. 12 (the CRS,
[crs.md](crs.md)), 10.4.6 and 10.11.13 (the VDDUSB supply and PWR_USBSCR),
11.3.1 and 11.3.2 (what a power reset, a Standby's exit and a system reset
put at their reset values), 11.8.24, 11.8.31 and 11.8.43 (the block's reset,
its clock enable and RCC_CCIPR4.USBSEL), 11.4.9 (the oscillators a Stop
turns off), 2.1.5, 2.1.7 and 16.4.10 (the bus matrix and the GPDMA's bursts);
**DS14258** Rev 6 table 16 (USB_DM and USB_DP at AF10 on PA11 and PA12),
table 44 (the HSI48), tables 117 to 119 (the transceiver, tSTARTUP 1 us),
table 21 (the block's kernel ceiling), tables 45 and 46 (the HSI and the
CSI); **DS14540** tables 15, 42 to 44 and 112, the same facts for the
STM32H523; **ES0565** Rev 9 2.20.1 and **ES0621** 2.19.1 (the one USB
erratum); **PM0264** Rev 8 4.2 (the NVIC the line guard and the pend use).
The reset cause: [reset.md](reset.md). The vendor's library read as the
oracle of shape and cost: ST's STM32H5 HAL v1.7.0 (`stm32h5xx_hal_pcd.c`,
`stm32h5xx_ll_usb.c`).

Code: `stm32h5/usb.hpp`, the family's table of facts and the names, over
`crs.hpp`, `pwr.hpp`, `reset.hpp`, `clock.hpp`, `pin.hpp` and
`device_tables.hpp` (the facts read off each part's device header). Family
fixture: `test/family_stm32h5/usb.cpp` and the units that must not compile,
under `brio check stm32h5`. Test suite: the version's, `test_st_usb_v4`, on
the HSI48, and the same letters with the 48 MHz from a PLL,
`test_st_usb_v4_pll1` (PLL1's Q beside a system clock of 240 MHz) and
`test_st_usb_v4_pll3` (PLL3's Q, the system at 250 MHz). All three have
passed on an STM32H562RGT6, but for the host's suspend
([../st/usb_v4.md](../st/usb_v4.md), "The suite").

## The instance

| | |
|---|---|
| on which parts | every part class RM0481 covers; the H5Ex/H5Fx have an OTG core instead, and the H503's block is RM0492's: the driver is refused by name on both (`neg/usb_manual_unread.cpp`) |
| base address | 0x4001 6000, the packet memory at 0x4001 6400 |
| clock gate and reset | APB2ENR.USBEN, APB2RSTR.USBRST, bit 24 |
| bus clock | APB2's, which this stratum keeps at HCLK |
| 48 MHz | RCC_CCIPR4.USBSEL: 01 PLL1's Q, 10 PLL3's Q (PLL2's on the H543/H553), 11 the HSI48 |
| interrupt | `USB_DRD_FS_IRQn` (74), the block's alone |
| pads | PA11 (D-), PA12 (D+), alternate function 10 |

**The 48 MHz.** `UsbKernel::hsi48 | pll1_q | pll3_q` are USBSEL's codes;
`usb_pll2_q<>` is code 10's name on the H543/H553 and exists there alone
(`neg/usb_pll2_q_absent.cpp`); `usb_kernel_pll(kernel)` names the PLL output
behind a code. DS14258 table 21's ceiling for the clock is 50 MHz.
`release()` stops the CRS where `init()` started it - USBSEL at 11 is what
says so - and puts USBSEL back at no clock; the HSI48 itself stays on, since
the RNG may run on it (`Rcc::hsi48_enable(false)` turns it off).

**The supply.** The transceivers run on VDDUSB, 3.0 to 3.6 V, and stay
isolated from the block until PWR_USBSCR.USB33SV is set, after the level
detector (USB33DEN) reports USB33RDY (10.4.6). `init()` does both and
answers false when the supply never comes, the detector and the HSI48 turned
off again where it had found them off.

**The boot cause.** `Reset::boot_cause()` ([reset.md](reset.md)) reads cold
only for a power-on or a brown-out this boot followed, from the record taken
at the image's start; every other reset is warm. A debugger's flash whose
loader overwrites `.noinit` loses the mark of an earlier run, and the boot
after it reads cold: the first raise then skips the minimum, while the reset
and the flash have held the line down far longer than a hub needs to see the
disconnect.

**The erratum.** The 800 ns of ES0565 2.20.1 (ES0621 2.19.1 on the H523) are
waited on the cycle counter, 200 cycles at 250 MHz. ST's library waits ten
turns of a volatile countdown (`PCD_RX_PMA_CNT`): each turn two loads from
the stack, a subtract, a store, a test and one or two taken branches, 6 to
10 cycles by its instructions compiled at -Os and -O2 (counted, not
measured), 60 to 100 cycles for the ten, 240 to 400 ns at 250 MHz - less than
the erratum asks.

**The same program from a PLL** changes two lines of the version's page, and
drops the CRS with the HSI48:

```cpp
using SysClock = brio::Clock<brio::ClockSource::pll_hse, 250'000'000, board::hse_hz, brio::HseMode::crystal,
                             brio::PllOutputs{.pll3_q = 48'000'000}>;   // in board::Clock's place
using Usb = brio::UsbOn<brio::UsbKernel::pll3_q>;                       // in brio::Usb's place, everywhere
```

**After a Stop** (a program that stops with the port configured, the host's
bus still running; the device's sleep ceiling keeps the idle path out of
Stop while it is attached, so this is a program's own sleep site). On a PLL
output nothing is owed: once the sleep site's `resume_clock()` has locked
the PLL the block counts the host's frames again and the device is still
configured. On the HSI48 the block is deaf - the Stop turned the oscillator
off and nothing puts it back - until the program starts it
(`Rcc::hsi48_enable(true)`, `Rcc::hsi48_wait_ready()`); the CRS kept its
enable bits and the block its registers, and the frames come again. What
works whatever happened is the device taken off the bus and back:
`UsbDetach`, then `UsbAttach`.

## The hand-over's window

Endpoint zero's hand-over is safe against a setup packet that lands inside it
while its window, from the first CHEP0R read to the corrective store, is
shorter than 2410 ns ([../st/usb_v4.md](../st/usb_v4.md), "Endpoint zero at a
setup packet"). The figures here are worked out for an STM32H562 from the
instructions the compiler gave the sequence and a model of the core's cost,
not measured, and nothing in the build recomputes them.

The longest path - a stall's - is 33 instructions, among them 4 taken
branches, 3 literal loads and the 4 CHEP0R accesses, fetched from SRAM. The
model bounds a path at two HCLK cycles an instruction, three more a taken
branch, two more a literal load, one more for each register a multiple load
or store moves beyond its first, and for each access to the block four HCLK
cycles and two PCLK2 cycles (the bridge's AHB side, the APB's setup and
access phases). With every bus at the system clock ([clock.md](clock.md))
and the core alone on them that is at most 108 cycles:

| system clock | window, the core alone | against 2410 ns |
|---|---|---|
| 250 MHz | 432 ns | closed |
| 45 MHz | 2401 ns | closed, 9 ns to spare |
| 44 MHz | 2455 ns | open |
| 12 MHz, the least `init()` accepts | 9001 ns | open |

The 9 ns at 45 MHz are under one cycle of that clock: a compiler that lays
the sequence out one instruction longer moves the threshold.

ANOTHER BUS MASTER lengthens the window. The hand-over is fetched from
the SRAM it runs from, and every access the core makes to a slave of the
bus matrix - a fetch, a literal, a store to the stack, an access to the
block behind the AHB1 bridge - can first wait for one transfer of every
other master requesting the same slave, the matrix arbitrating by round
robin (RM0481 2.1.7). The masters a brio program runs are the GPDMAs'
four master ports (2.1.5), whose longest transfer is a burst of half the
channel's FIFO, 16 bytes on channels 4 to 7 (16.4.10): 16 cycles at byte
beats on an SRAM, which the matrix serves with no wait state, 4 at word
beats. The model counts the core's accesses as a fetch and at most one
data transfer (a literal, the stack, the block) per instruction, two more
fetches per taken branch (the target's word and one word fetched past
the branch - the core's manuals give no prefetch depth, so the one word is
an assumption), and every register a
multiple transfer moves beyond its first: 74 on the longest path. The
term is 74 x masters x the longest transfer:

| load beside the hand-over, at 250 MHz | window | against 2410 ns |
|---|---|---|
| the core alone | 432 ns | closed |
| four ports copying words, sixteen copies | 5168 ns | open |
| two ports copying words (source and destination on one SRAM) | 2800 ns | open |
| four ports, bursts of 16 bytes | 19376 ns | open |

So the window is closed from 45 MHz up only with no DMA on the SRAM the
hand-over runs from: SRAM1, where `.data` carries `.ram_text`
(stm32h5/ld/) and a small image keeps its buffers too. A program's DMA load,
and a clock below 45 MHz, compile.

## The cost

Counted in the release listing of `console_usb` for the STM32H562RGT6, the
paths a packet takes in the driver:

| path | instructions |
|---|---|
| a bulk OUT packet's service, double-buffered, a credit beyond it (`service()`): the register read, the store that clears VTRX and grants the next packet, the settling's wait, the count, the report's bit | 106 at most, plus the copy's 64 and the wait's turns |
| a bulk IN packet handed over, 64 bytes from a word boundary, endpoint not halted (`submit_in()`) | 47, plus the copy's 64 |
| endpoint zero's hand-over, from the first CHEP0R read to the corrective store, the longest path | 33 |

The two copies are word loops of four instructions, a load, a store, a
compare and one taken branch a word. Against the bus, one bulk packet every
52.6 us is 13 150 cycles at 250 MHz.

Measured with the driver this one was made from, on an STM32H562 at 250 MHz
(fewest cycles of 64 runs, interrupts masked, each run after an untimed one
that warms the instruction cache):

| | cycles |
|---|---|
| a CHEP register read | 6 |
| a packet-memory word read / write | 6 / 4 |
| `pma_write()`, 64 bytes into the packet memory | 82 |
| `pma_read()`, 64 bytes out of it | 145 |
| ES0565 2.20.1's wait, per received packet | 200 |

The suite's letter `h` prints the same figures, the two copies and endpoint
zero's hand-overs, and the vector's cycles and entries a packet; letter `s`
prints the vector's under the GPDMA's copies. They judge nothing.

## Bench findings

Measured on two STM32H562 boards (an STM32H562RGT6 and an STM32H562VGT6) and,
where a line says so, on an STM32H523CET6, with the driver this one was made
from: the console on the probe's UART, the board's USB-C to a Linux host,
cdc-acm bound to the CDC port, pyserial as the host end, many runs on each
board, both STM32H562 boards enumerated at once and told apart by their
serial strings. On each of the three clocks the echo came back byte-exact at
414 to 419 KB/s round trip, the counting stream in at 606 KB/s with no break,
the halts byte-exact over 273 to 274 rounds, every halt standing, the
zero-length packet after 1024 bytes.

- THE BRING-UP: `init()` in 11 us with the HSI48 already running (its
  start-up is 2.1 us typical, DS14258 table 44), VDDUSB valid, the CRS
  on, USBSEL on the HSI48, the pull-up down; the erratum's wait 200
  cycles at 250 MHz.
- THE ENUMERATION: the host configures the STM32H562RGT6 0.34 to 0.45 s
  after the pull-up rises - two bus resets, 13 setups, 3 stalls
  (requests the device's rules answer with a stall, the device qualifier
  among them) - and reads the eighteen device bytes, the 67
  configuration bytes and the three strings back; the CDC port's three
  endpoints take three registers, the bulk OUT double-buffered with its
  two credits armed. That is behind a 34d1:0609 hub chip. Hub names on
  this page are chips as the host enumerates them, not boxes: both of
  these hang from one upstream VIA 2109:2822 chip, and a change of port
  can change the chip. Behind a second VIA 2109:2822, downstream of the
  first, the same board took 0.61 to 0.64 s and the STM32H562VGT6 0.63
  to 0.65 s, fifteen enumerations each, every one with a third bus reset
  and a fourteenth setup, the two boards' cables exchanged with respect
  to the first figure: in these thirty enumerations the longer time went
  with the hub, not with the board or the cable. The STM32H562VGT6 alone
  behind the VIA took 1.8 to 2.7 s in some other enumerations, not
  explained. No packet-memory overrun was counted in any; bus errors are
  the bullet BUS ERRORS below.
- THE REGISTERS: a bulk OUT alone reads back CHEP 0x2105 (EA 5, bulk,
  EPKIND, receive NAK), its IN twin folds it to 0x2025 (both directions
  NAK, EPKIND clear); with endpoint zero and seven numbers holding the
  eight registers, a further claim is refused. Deconfigured, every
  status is disabled at once, the fields are kept while the registers drain,
  and the next claim clears them after the drain.
- THE FRAMES: 100 frame numbers in 100 ms, FNR locked.
- SUSPEND IN THE ATTACH WINDOW: the pull-up up, the host not yet talking
  (its debounce), SUSP comes **3002 to 3008 us** later on both STM32H562
  boards - the chapter's 3 ms - and the host's reset raises WKUP before the
  enumeration. Detached (pull-up down), 200 ms raised neither a suspend
  nor a bus reset (observed, not judged).
- THE HOST'S SUSPEND AND THE REMOTE WAKE-UP: with the kernel's runtime
  autosuspend armed on the closed port (a delay of 1 s), the host
  suspends the device; SUSPEN set, SUSPRDY confirmed, the frame number
  frozen for 500 ms; L2RES driven 5 ms wakes the host, which resumes the
  bus (frames again, FNR locked 17.0 to 18.0 ms after the signalling
  ended on the STM32H562RGT6, 18.0 to 19.0 ms on the STM32H562VGT6) with
  the configuration kept. One run of some sixty on the STM32H562VGT6
  failed: during the resume the host's kernel reset the hub in front of
  the board, and the device behind it with it ("reset high-speed USB
  device" on the hub in the kernel's log), so the configuration was gone
  when the letter looked. The board was alone on that hub, the VIA,
  which suspends with it; the hub the STM32H562RGT6 was on, the
  34d1:0609, carries the probes as well and stays awake. Every other run
  was green on both.
- STALLS AND TOGGLES: both directions of the bulk pair stall and read
  back; the release puts the IN at NAK with DTOGTX 0 and the
  double-buffered OUT at VALID with DTOGRX 0 and SW_BUF 1 (its grant);
  endpoint zero takes a stall on both directions.
- A REQUEST THE DEVICE NEVER SAW: behind the VIA hub a CLEAR_FEATURE now and then comes back to the host as failed while the
  device's counts show it neither received nor stalled; the host script
  repeats such a request and counts it, and the echo stayed exact. Both
  boards see it there, at about the same rate: four of 338 578 control
  requests on the STM32H562RGT6 and five of 338 596 on the STM32H562VGT6
  (sixty runs each, all green, the boards on two ports of one hub), and
  three of some 345 000 in two other series of the STM32H562VGT6; the
  errno, read in the first of those, was EPIPE, the kernel's name for a
  STALL. Three more runs there stopped on the same error under a script
  that did not repeat. Behind the 34d1:0609, with the other cable, the
  STM32H562RGT6 had none in 175 113 requests counted and some 375 000
  more worked out from the rounds of the runs that did not count them.
  So the failure goes with the VIA hub and not with a board or a cable.
  That the hub answers in the device's place is still an inference:
  there is no bus analyser on the bench.
- THE DOUBLE-BUFFERED OUT'S BUFFER ORDER, against table 687, is on the
  version's page ([../st/usb_v4.md](../st/usb_v4.md), "What the silicon
  does"): measured on the STM32H562 and on the STM32H523.
- BUS ERRORS: ISTR.ERR, an error the host retries, has been counted on the
  STM32H562RGT6's board with the CRS's automatic loop stepping the HSI48,
  most of them within 100 us after a step; why a step makes one is not
  established. Twenty echoes of seven seconds of the host's inside
  a ten-second window a configuration (forty at 90), the trim's steps counted
  beside the errors by an instrumented copy of the suite:

  | the tolerance limit FELIM, ticks | steps in an echo, mean | echoes with an error | errors |
  |---|---|---|---|
  | 34, ST's own default | 550 | 19 of 20 | 113 |
  | 42, 12.4.6's formula with the typical step | 78 | 12 of 20 | 24 |
  | 60 | 3 | 0 of 20 | 0 |
  | 90, the driver's | 3 in all forty | 0 of 40 | 0 |
  | the trim held still | 0 | 0 of 20 | 0 |

  So a step cost an error once in some sixty-five at 42 and once in a
  hundred at 34: the 24 errors at 42 and 107 of the 113 at 34 fell within
  100 us of a step, and the other six are in the histogram's last bin, where
  the trial's way of dating a step may have put them. The same changes of the
  trim made by hand at each frame, 31 to 32, 32 to 33 and 30 to 31, 30 003 a
  pair on each of the two boards, gave one error in all (on the
  STM32H562RGT6, 31 to 32), and the STM32H562VGT6, whose automatic loop
  stepped 266 times in ten echoes at 42, had none. No other echo found in
  the logs of either board has an error at a limit of 60 or more or on a PLL's
  output, where no CRS runs; the errors at 42 had stayed with the
  STM32H562RGT6 when it took the other board's cable and the other hub. No
  byte was lost (every echo byte-exact). The limit the driver sets and its
  arithmetic are in [crs.md](crs.md). An enumeration has counted one error on
  PLL3's Q of the STM32H562VGT6, where no CRS runs. PMAOVR, which "must never occur during normal
  operations" (61.6.2), stayed at zero in every run.
- A HOST-SIDE TRAP: ModemManager probes a new CDC port that declares the
  AT-commands protocol - the CDC port declares protocol 1
  (util/usb/cdc_port.hpp) - and may take what a program sends when the
  port opens (seen here: four bytes not ours in the port's receive count,
  under the kernel console over this block). A udev rule that sets
  `ENV{ID_MM_DEVICE_IGNORE}="1"` for the device's vendor and product
  keeps it away.
- THE 48 MHZ FROM A PLL, the CRS off: the suite built over PLL3's Q (the
  system at 250 MHz) and over PLL1's Q (the system at 240 MHz, PLL1 a
  480 MHz VCO, P / 2 and Q / 10), each from the 8 MHz crystal, the HSI48
  path beside them, every letter green on each and no bus error counted
  but for one in an enumeration on PLL3's Q of the STM32H562VGT6; `init()`
  in 11 to 12 us with USBSEL 10 or 01 and the HSI48 off.
- RELEASE AND THE CRS (twenty times on each board on the HSI48
  and on PLL3's Q, five on PLL1's): after `release()` USBSEL reads 0 and the
  CRS the driver had started is stopped; a CRS the program starts on the LSE
  after that is still running after another `release()`, and on a PLL kernel
  a USB brought up beside it and released leaves it running, its SYNCs
  coming.
- A STOP WITH THE DEVICE CONFIGURED (twenty times on each board on
  the HSI48 and on PLL3's Q, five on PLL1's; 5 ms at SVOS3, no traffic): after
  `resume_clock()` the block counts no frame in 20 ms on the HSI48 and 20 of
  20 ms once the HSI48 is started, and 20 of 20 at once on a PLL output; the
  device is still configured, with no reset, no request and no bus error.
- THE THROUGHPUT (the port's pour and the host's, twelve runs of each over
  the two boards): the device poured 832 to 1024
  KB/s into the port in 3 s and took 898 to 968 KB/s from the host in 2 s,
  with sixteen copy engines beside as without; the vector
  spent some 600 cycles a packet pouring and some 920 taking, so the rate
  is the host's schedule against the bus's 1216 KB/s - one run of the
  same image poured 644 KB/s and others took 702 to 731, with every packet
  taken and no overrun.
- CONFIGURED AFTER THE HOST: the host took SET_CONFIGURATION's
  status stage 800 to 810 us after the device had answered it, on the
  STM32H562RGT6, ten attaches; the device reads CONFIGURED only once it
  has, or once the host's next request shows it moved on
  (util/usb/usb_device.hpp, [design/usb.md](../design/usb.md)), so a
  program that leaves the bus on CONFIGURED leaves after the host's
  request, never inside it, where the host fails the request ("can't set
  config #1": error -32 behind one hub chip, -71 behind another).

## Not covered yet

Driver gaps of this chip (the block's are on
[the version's page](../st/usb_v4.md)):

- The HSI48 path on every part but the STM32H562, H563 and H523: the
  CRS's tolerance limit is derived from the HSI48's trimming step, in
  data sheets not read ([crs.md](crs.md)); the PLL path compiles there,
  not run.

Implemented but not bench-verified, each with what would measure it:

- The driver in its present form, on any STM32H5: the suite, on the two
  cables the version's page describes.
- The cost, counted again for this driver in the listing and not measured:
  the suite's letters `h` and `s` print it.
- `Reset::boot_cause()`'s cold reading after a power cycle, and warm after
  a pin reset: a power cycle of the hub's port and the reset pin would
  establish each reading (the watchdog's and a Standby's exit are read on
  the chip, [reset.md](reset.md)).
- The PLL path on every RM0481 part but the H562 and the H523 (PLL2's Q
  on the H543/H553 among them): compiled for every header, the block and its
  packet memory identical by RM0481 61.2 and table 684, the pads taken
  from DS14258 and DS14540; one of those parts on a board, its port
  enumerated, would measure it.

Measured, and repeated by no test: the Stop with the device configured, the
CRS left running by a `release()` under a PLL, the bus errors against the
CRS's limit, the CDC port's rates against pyserial. `console_usb` is the
CDC port on a board.
