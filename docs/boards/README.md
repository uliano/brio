# Boards

The boards brio is tested on, one page each, for a programmer who has
one of them on the desk or is choosing one. A board page says what the
board is and which part it carries, what it offers a brio program (the
clocks, the LED and the button, the console bridge, the probe, the
wires a two-board test needs), how it is connected and flashed, the
traps its silicon or its layout sets for a program, and what has been
tested on it. This page is the index of those pages and the explanation
of the vocabulary they all use: a board's type, the key the bench tool
`bin/brio` and the build know a board by, and its board file, the
header that states the same assembly's facts to the compiler.

Nothing here is a desk. Which board is plugged into which socket, with
which probe, is the bench manifest, a file each desk keeps for itself
(below, "How a board joins the bench"). A page names the stratum a
board belongs to: a stratum is a directory of `brio/` holding one
architectural layer, and a target's stratum is its family's driver set
([../README.md](../README.md)).

| Board | Part | Type | Page |
|-------|------|------|------|
| a self-built AVR128DB48 board | AVR128DB48 | `db48` | [avr128db48.md](avr128db48.md) |
| a self-built 48-pin board, REV 1.2 of a DA/DB/EA design, fitted with an AVR128DA48 | AVR128DA48 | `da48` | [avr128da48.md](avr128da48.md) |
| the same REV 1.2 board fitted with an AVR64EA48 | AVR64EA48 | `ea48` | [avr64ea48.md](avr64ea48.md) |
| a self-built 64-pin board, REV 1.3 of a DA/DB design, fitted with an AVR128DB64 | AVR128DB64 | `db64` | [avr128db64.md](avr128db64.md) |
| a self-built ATSAMC21J18A board | ATSAMC21J18A | `c21j` | [samc21j.md](samc21j.md) |
| ST Nucleo-G0B1RE | STM32G0B1RE | `g0b1re` | [nucleo-g0b1re.md](nucleo-g0b1re.md) |
| ST Nucleo-G071RB | STM32G071RB | `g071rb` | [nucleo-g071rb.md](nucleo-g071rb.md) |
| ST Nucleo-G031K8 | STM32G031K8 | `g031k8` | [nucleo-g031k8.md](nucleo-g031k8.md) |
| a WeAct STM32G0B1 core board V1.0 | STM32G0B1CBT6 | `g0b1cb` | [weact-g0b1cb.md](weact-g0b1cb.md) |
| a CH32V006K8U6 module | CH32V006K8U6 | `v006k8` | [ch32v006k8.md](ch32v006k8.md) |
| a WeAct CH32V00x core board fitted with a CH32V006F8U6 | CH32V006F8U6 | `v006f8` | [weact-ch32v006f8.md](weact-ch32v006f8.md) |
| WCH's CH32V003F4P6 evaluation board | CH32V003F4P6 | `v003f4` | [ch32v003f4.md](ch32v003f4.md) |
| a WeAct CH32V203C8T6 core board | CH32V203C8T6 | `v203c8` | [weact-ch32v203c8.md](weact-ch32v203c8.md) |
| a WeAct CH32V303CBT6 core board | CH32V303CBT6 | `v303cb` | [weact-ch32v303cb.md](weact-ch32v303cb.md) |
| WCH's CH32V303 evaluation board (CH32xx0xV-R0-1v0) | CH32V303VCT6 | `v303vc` | [ch32v303-evt.md](ch32v303-evt.md) |
| WCH's CH32X035 evaluation board, QFN20 edition | CH32X035F8U6 | `x035f8` | [ch32x035-evt-f8u6.md](ch32x035-evt-f8u6.md) |
| a WeAct CH32X035 core board | CH32X035F8U6 | `x035f8` | [weact-ch32x035f8.md](weact-ch32x035f8.md) |
| Raspberry Pi Pico | RP2040 | `pico` | [pico.md](pico.md) |
| a WeAct RP2040 board | RP2040 | `weact2040` | [weact-rp2040.md](weact-rp2040.md) |
| a WeAct RP2350A core board V2.1 | RP2350 (QFN-60) | `weact2350a` for its Cortex-M33 pair, `weact2350a-rv` for its Hazard3 pair | [weact-rp2350a.md](weact-rp2350a.md) |
| a WeAct RP2350B core board | RP2350 (QFN-80) | `weact2350b` for its Cortex-M33 pair, `weact2350b-rv` for its Hazard3 pair | [weact-rp2350b.md](weact-rp2350b.md) |
| ST STM32F429I-DISC1 | STM32F429ZI | `f429zi` | [stm32f429i-disc1.md](stm32f429i-disc1.md) |
| ST Nucleo-F446RE | STM32F446RE | `f446re` | [nucleo-f446re.md](nucleo-f446re.md) |
| a WeAct STM32F411CE black pill | STM32F411CE | `f411ce` | [blackpill-f411ce.md](blackpill-f411ce.md) |
| ST 32F469IDISCOVERY | STM32F469NIH6 | `f469ni` | [stm32f469i-discovery.md](stm32f469i-discovery.md) |
| a WeAct STM32H5 64-pin core board V1.1 | STM32H562RGT6 | `h562rg` | [weact-h562rg.md](weact-h562rg.md) |
| a WeAct STM32H5 100-pin core board V1.1 | STM32H562VGT6 | `h562vg` | [weact-h562vg.md](weact-h562vg.md) |
| a WeAct STM32H5x3Cx core board V1.0 | STM32H523CET6 | `h523ce` | [weact-h523ce.md](weact-h523ce.md) |
| a WeAct STM32G4xx Core Board Long V1.0 | STM32G474CEU6 | `g474ce` | [weact-g474ce.md](weact-g474ce.md) |
| the harness: a board under test and an RP2350B that plays the far end of its wires (no board has run it) | RP2350 (QFN-80) | `weact2350b` | [harness.md](harness.md) |

## How a board joins the bench

Three things have to be true before `brio flash <board> <app>` can put
a program into a board, and they are kept apart on purpose: the build
must know how to compile the program for that kind of board, the desk
must know which physical board is which, and the tool must put the two
together. A verb is the action word after `brio` in a command.

**The build knows board types, never physical boards.** A board type
names an assembly - a PCB with the chip, the crystals and the jumpers
fitted on it - and everything that follows from it: which of the
sibling CMake projects compiles for it, which release preset that
project uses, which board file the build reads (below, "The board
file") and how firmware gets in. Every application under a
project's `src/apps/` becomes one CMake target per board type it names
in its own header comment, discovered at configure time: an app that
builds for more than its project's default board says so with a line
such as `// build: boards = db28,db32,db48` or `// build: boards =
g0b1re,g071rb,g031k8`. A configure targets exactly one package (one
configure preset per package), so switching the preset switches which
apps have a target. There is never a target per physical board.

A test suite whose whole image does not fit the smallest part of its
family declares its groups of letters, `// build: groups = abg,cdf,e`
(a letter is one command key of a suite's console, the group of
verdicts it runs). On a board type its project lists as splitting, the
suite builds as one image per group, `<app>-1`, `<app>-2` and so on,
each carrying the letters its group names and registering those alone
(`util/testbench.hpp` does the selection), while on every other board
the suite is one image with every letter. The splitting board types
are the CH32V00x project's `v003f4`; the CH32V203 project's `v203c6`,
`v203f6`, `v203g6` and `v203k6`; the STM32G0's `g031k8`; the SAM C21's
`c21j`; every CH32X035 board type, all seven parts having the same
62 KB; and the AVR project's `ea48`, whose images are held to the
ATmega4809's 48 KB and 6 KB. A suite may also name one board type's own
groups, `// build: groups.v006k8 = rtmpdes,uw`, which split it on that
board type alone and replace the plain line there, on a splitting board
too. The rule and its reasons are in
[design/overview.md](../design/overview.md), "A suite's image fits the
family's smallest chip"; those six projects are the ones with the axis.
One more line belongs to the CH32X035 project alone: a program on its
preemptive kernel says where the kernel's scheduler path runs,
`// build: scheduler = ram` (the default, the line absent) or
`// build: scheduler = flash`
([../ch32x035/platform.md](../ch32x035/platform.md), "The scheduler's
place"). `brio check` links every app on every preset of its project, and
`brio fit` lists each image's flash and RAM against its part's, or
against the smaller tier its project holds it to.

**The desk knows physical boards: the bench manifest.** The manifest is
a plain Python dict naming each board on the desk by an entry name, its
type, the label the chip is expected to carry, its console and its
programmer. The file in the repository,
`cli/bench/bench_boards.py`, is an example with entries for ten of the
board types over four of the programmer kinds the tool drives (the
others appear in its comments); the
desk that is really there is `private/bench_boards.py`, which
`bin/brio` loads first when it exists and which is never published.

A board's name is short and says what it is: one letter for the family
(`a` AVR, `s` SAM, `g` STM32G0, `f` STM32F4, `w` WCH QingKe, `r`
Raspberry Pi), then the chip's mark - the series for an AVR (`adb`,
`ada`, `aea`, `am0` for the megaAVR 0-series), the number elsewhere
(`sc21`, `gb1`, `f446`, `w203`, `r2350`). A number after a dot tells
identical boards apart (`adb.1`, `adb.2`) and appears only when the
desk holds more than one; the bare name of such a board is refused
with the list. The same board reached another way is a VIEW of it,
named after a further dot and declared inside the board's entry as
the fields it changes: `u` a console over the board's own USB, `rv`
the image built for the chip's other architecture, `c1` a second
core's console. So `brio run r2350.rv.u a` drives the RP2350 board
built for RISC-V through its USB console, and the probe's serial is
written once, in the board's entry. The grammar is checked when the
manifest is read (`cli/bench/common.py`, `board_entry`).

**The tool puts the two together.** `brio flash <board> <app>` builds
the app for the board's type and flashes it through the board's
programmer; `brio run <board> z` drives the board's console and judges
the suite's `ALL: N pass, M fail` line, reporting the count of checks
skipped when the line carries one (below, "How a suite's letters wait
and decline"); `brio console <board>` prints
the device path and speed for a monitor of your own. On a board that
splits a suite, `brio flash` takes the group image's name
(`test_ch32_adc-2`) and refuses the bare name with the list of its
images, and `brio run` judges each image's own `ALL:` line. An image
kept outside the tree - a reference build, a step of a bisection - goes
in with `brio flash <board> --elf PATH`, no app name and no build,
through the same programmer path and with the same resets a built app
gets (a WCH-Link not reset after a programming garbles its console from
then on: [the WCH-Link page](../probes/wch-link.md)); the boards whose
mechanism wants another format - avrdude a `.hex`, the ST-LINK's drive a
`.bin` - take an app name only.

## The board type decides the project and the flash mechanism

Each type belongs to one project and one way of writing firmware:

| Types | Project | Written by |
|-------|---------|------------|
| `db28`, `db32`, `db48`, `da48`, `ea48` | `avrxt/` | avrdude over UPDI, through an EDBG-class probe |
| `c21j` | `samc21/` | OpenOCD over SWD, through a CMSIS-DAP probe |
| `g0b1re`, `g071rb`, `g031k8` | `stm32g0/` | OpenOCD through the Nucleo's own ST-LINK |
| `g0b1cb` | `stm32g0/` | OpenOCD through a standalone ST-LINK |
| `v006k8`, `v006f8`, `v003f4` | `ch32v00x/` | WCH's OpenOCD fork through a WCH-Link |
| `v203c8`, `v303cb`, `v303vc` | `ch32vx03/` | WCH's OpenOCD fork through a WCH-Link |
| `x035f8` | `ch32x035/` | the same fork through a WCH-LinkE |
| `pico`, `picow`, `weact2040` | `rp2040/` | OpenOCD through a CMSIS-DAP probe, the Raspberry Pi Debug Probe |
| `weact2350a`, `weact2350a-rv`, `weact2350b`, `weact2350b-rv` | `rp2350/` | Raspberry Pi's OpenOCD fork through the same probe, in two sessions |
| `f429zi`, `f446re`, `f411ce`, `f469ni` | `stm32f4/` | OpenOCD through an ST-LINK, the board's own or a standalone STLINK-V3 |

The table of types in the code is `BOARD_TYPES` in
`cli/bench/common.py`, and the probes and their mechanisms are
[../probes/README.md](../probes/README.md)'s.

**On one chip the type carries the processor architecture as well.**
The RP2350 runs a pair of Cortex-M33 cores or a pair of Hazard3 RISC-V
cores over one set of peripherals, and which pair runs is decided by
the image in the flash. One physical board therefore wears two types:
`weact2350b` builds it for Arm and `weact2350b-rv` for RISC-V, the same
hardware and the same probe, differing only in the preset the type
names - in the manifest one board with an `rv` view (and the same for
`weact2350a` and `weact2350a-rv`, whose presets build for the QFN-60). Both are written
by the same verb, which does not depend on the state the board is in:
a rescue over the debug port alone, then
programming as core 0 of the Arm pair, then a reset that hands the chip
to whatever the new image asks for. So the board is recoverable from any
state a program can put it in, whichever architecture was running
before ([../probes/raspberry-pi-debug-probe.md](../probes/raspberry-pi-debug-probe.md);
the sequences are `cli/bench/flash.py`'s).

## The board file

A board page is the prose about an assembly, written for a person; a board
file is the same assembly's facts written for the compiler. It is one C++
header, `boards/<type>/board.hpp` at the repository's root beside `brio/`,
one directory per board type that has a board: today the STM32G0 project's
`g0b1cb`, the CH32V00x project's `v006k8`, `v006f8` and `v003f4`, the AVR
project's `db48`, `db64`, `da48` and `ea48`, the CH32V203/CH32V303
project's `v203c8` and `v303cb`, the STM32H5 project's `h562rg`, `h562vg`
and `h523ce`, and the RP2350 project's `weact2350a` and `weact2350b` - one
directory for each of these last two boards, which its two architectures'
types share (`weact2350a-rv` reads `boards/weact2350a/`), the configure
choosing it by the package it builds for. The AVR types with no board,
`db28` and `db32`, whose presets exist to link the family's guard, have no
directory, and neither have the CH32V203/CH32V303 project's eleven other
types (the evaluation board's `v303vc` among them, its facts on its page
alone).

**The build chooses the file; the program asks nothing.** A project
puts `boards/<type>` on the include path of every app it configures for
that type, the experiments' app halves included, when the directory
exists, and a program writes `#include "board.hpp"`. It never tests
which board it is built for. A program that includes the file on a
type with no directory fails to compile, which is the right answer: it
reads facts that no board of that type states.

**What goes in: only what is fitted on the board.** LEDs and their
polarity, buttons, crystals (fitted or not, and their rate), the
console's instance, route and bridge, a standard bus's instance and
route and the devices fitted on it, fixed circuits that take pads
(WeAct's software-USB resistors on PD3..PD5 of its CH32V006F8U6 board),
jumpers, nets that join pads (the dividers and the regulator's mode
pin on GP24, GP29 and GP23 of WeAct's RP2350A board), and option bytes
or fuses as the desk
leaves them where a program depends on them. Every fact is a constant
or a type alias in one namespace, `board`: `board::Led`,
`board::has_crystal`, `board::Clock`, `board::pc_pe_jumpers`. Each file
also defines `board::type`, the board type as a `std::string_view`
(`"v006f8"`; on the RP2350, whose boards wear two types each, the
board's name, `"weact2350a"` for both of its types), for the one
question no fact answers: which plan of wires a two-board pair follows.
A program asks it as `board::is("v006f8")`,
which the compiler decides whatever the optimization level (it is
`consteval`), so a choice keyed on the board costs no code in a debug
build either. A fact that something is absent is a fact
too (`board::xosc32k` false, no 32 kHz crystal), so that a program
reads the same names on every board of its project. The file holds
constants only and forms no code.

A fact of the assembly no board file states yet, and nothing checks: a
Type-C receptacle whose CC lines are tied to the chip's own CC pads and
to their arming pads, on the parts that have a UCPD (an STM32G071,
G081, G0B1 or G0C1's PA8, PB15, PD0 or PD2; an STM32G4's PB4 or PB6 but
the G411's and G414's; an STM32H5's PB13 or PB14 but the H503's), is a
sink through the chip's dead-battery pull-down, which any pin verb on
those pads releases; a program on such a board leaves them unconfigured
([../stm32g0/port.md](../stm32g0/port.md), "A board powered from its
Type-C port resets in a loop", and the same section of the STM32G4's and
the STM32H5's port pages).

**What never goes in.** The chip's own facts - its package, the pads it
bonds, its instances, its errata - stay in the target stratum under
`brio/`, where every program for the part finds them. The board file only
states that the part the build names is the one fitted, with a
`static_assert` on the stratum's part identity (`brio::device::part` and
`brio::device::package` on the CH32V00x, `brio::avr_die` and
`brio::package_pins` on the AVR, `brio::package` and `brio::flash_part_kb`
on the STM32G0, `brio::package` on the RP2350 and on the STM32H5; the
STM32G0's and the STM32H5's board files also refuse any device header but
the part they name), so a board file compiled for another part is a
compile error. Nor does the wiring between two boards go in: the plan of a
pair (which pads of each end carry the SPI, I2C and serial links, which
peer the far board runs, the pull-ups on the pair's bus) belongs to the
pair, and stays in a header beside the apps that use it
(`ch32v00x/src/apps/ch32_pair.hpp`, `rp2350/src/apps/rp2350_pair.hpp`,
`stm32g0/src/apps/stm32g0_pair.hpp`, `stm32h5/src/apps/stm32h5_pair.hpp`),
which keys on `board::is()`.

**Where it sits.** Above the target strata, beside the apps: a board
file includes its target's headers, and nothing under `brio/` includes
a board file ([../design/overview.md](../design/overview.md), "Layering:
the strata"). The host test project's family fixtures compile without
one.

## Consoles and programmers

A console is for observing a board; firmware never goes in through it.
How a console is addressed depends on whether its USB bridge carries a
serial number. A bridge with none (a CH340) is addressed by
`/dev/serial/by-path`, which names the USB socket it is plugged into,
because two CH340s collide in `/dev/serial/by-id`. A bridge with a real
serial (a Nucleo's ST-LINK, a WCH-Link, the Raspberry Pi Debug Probe) is
addressed by `/dev/serial/by-id`, which is stable across sockets. macOS
has no `/dev/serial` tree: there a CH340 is `/dev/cu.usbserial-<location>`,
named after the USB location it is plugged into, which plays the role
of `by-path`, and a board used from both systems names its console per
system in the manifest (`{"linux": ..., "darwin": ...}`). `brio list`
reads the attached probes from sysfs on Linux and from the I/O Registry
on macOS.

A programmer is addressed by its own USB serial, and needs one only
when two of a kind are attached. The kinds the manifest knows,
`atmelice_updi`, `serialupdi`, `openocd_cmsisdap`, `openocd_stlink`,
`stlink_msd` and `wch_link`, are described on
[../probes/README.md](../probes/README.md).

## Identity in the chip

Two boards of one kind are indistinguishable by hardware, so each
carries something a test suite can print in its banner and a person can
compare against the manifest: an AVR board carries a label in its
USERROW, written once over UPDI
([../avrxt/userrow.md](../avrxt/userrow.md)); a SAM board is told by its
factory die serial; an STM32 by its 96-bit unique device ID.

## What a suite needs wired

Each test suite's own header comment is the map of what its letters
exercise and what must be wired for them. A single-board suite says
"nothing to wire"; a two-board suite names the peer firmware the other
board runs and the pins at both ends by their GPIO names. A peer board
carries the same brio build and the same bench tool; nothing
distinguishes the board under test from the instrument but the
application it runs.

The jumpers the suites of ST's peripherals want on each STM32 board are in
`test/st/nets_<family>.hpp`, one table a board, and the program
`test_st_harness` checks that they are in place
([../st/README.md](../st/README.md), "The wires of a board").

## The apps

Every application under a project's `src/apps/` is one `main()` and one
target, documented in its own header comment; `brio apps` lists them
all with that comment's first line. Three kinds share the directory:
demos and bench tools, which are disposable; the peers (`spi_peer`,
`twi_peer`, `usart_peer`, `sleep_peer`), the far end of a two-board
suite; and the bench test suites named `test_<target>_<subject>`, the
reference tests of the drivers they cover, which must keep passing
through every restructuring of the driver under them. Breadboard
experiments that were assembled once live under `experiments/`, each
with its own README.

## How a suite's letters wait and decline

A test suite prints its letters through one grammar, `util/testbench.hpp`'s
`TestBench`: each letter opens with its banner, `-- [<key>] <title>`,
its checks print `PASS` or `FAIL` lines, and it closes with the
letter's tally and, under the all-key, with the `ALL:` line `brio run`
judges. The banner's bracketed key is the one line `brio run` opens a
letter on: whatever else a suite prints, a benchmark's own `-- 100 kHz`
heading among them, is text, and `brio check` refuses the form `-- [`
in a string of any source but the bench's header, so that no suite can
print it of its own. Several things in the grammar serve the letters'
honesty rather than their bookkeeping.

**A run is judged from its own opening.** Every suite echoes the key it
reads on a line of its own, after the prompt it was waiting at, and
`brio run` judges only what follows that echo: a board still printing an
earlier run answers the new key only after that run's tail, its tally
and its `ALL:` line, and none of it is read as the new run's. Before it
sends the key the verb reads until the board says nothing for a moment
and throws what it heard away, without asking that it ended on the
prompt: a probe's serial bridge may keep the first part of what a board
printed while no host had the port open and drop the rest, the prompt
with it. It gives up without sending when the board is still printing
after the run's time-out. A capture with no echo of the key, or from a suite that opens
its letters with the banner, no banner after the echo, is reported as
"no run seen", never as a pass; one whose letters open with
`-- <title>`, the banner of an image built before the key entered it,
is reported as an image that predates this tree's banner and must be
reflashed. The help key `?` runs no letter: what answers it is
TestBench's menu, whose all-key line (`  z  every letter above`) stands
for the banner, and `brio check` refuses a suite that holds a
`TestBench` and never calls its `menu()`, or a string of its own holding
that line. The suite is the one `--app` names, else the one `brio flash`
last wrote to the board; a board whose suite the verb cannot name is
held to the banner.

**Two-board letters have a key of their own, and prove their peer
first.** A suite whose letters fall into two classes - those that judge
this board alone, runnable whatever the far board runs, and those that
need a peer, the far board running a peer image (`spi_peer`,
`twi_peer`, `usart_peer`, `uart_peer`, `sleep_peer`) - keeps them under
two all-keys: `z` runs the first class, a second all-key the second
(`TwoKeyTestBench`, `second_letter()`), each closing with its own `ALL:`
line. The second key is the suite's to choose among the keys its letters
leave free, `y` where it is free; its header names it. So a desk runs `z`
on every suite with the far board on any image and the second key with
the far board on the suite's peer, and a run of `z` holds no letter that
needs the peer. A letter of the board alone that judges what the others
left behind (the preemptive kernel's suites' letter `i`: objects idle,
pads given back) is a closing letter, last under both keys.

Whatever answers on a link wire is not yet the peer - a board on its
console echoes what it is sent, a loop-back returns it, a pulled-up line
reads a constant - so the suite names one proof
(`bench.peer_proof(answers, wire)`) that asks the far end for what only
the peer produces: a command its link protocol acknowledges with an ack
frame, or, for the Raspberry Pi pair's mode-line `uart_peer`, the 64-byte
pattern it sends on the mode line's rising edge. Every letter of the
second set runs the proof before its body. The proof is a precondition:
an answer prints `  the peer answered on <wire>`, a line no tally counts,
so a two-board letter whose body judges nothing still fails as one that
judged nothing; silence is the letter's failing verdict, `FAIL  no peer
answered on <wire>`, and its body does not run. Once the far end was
silent in a run of the second key, every later letter of that run fails
on the same line at once, without asking again. A two-board letter's own
check of its peer - wherever it runs: under the second key, by name, in
a split part's image of one letter - goes through the same proof
(`bench.peer()`), so a letter that needs a peer and has none fails in
those words and never skips. A suite whose letters need two peer images
(the preemptive kernel's link suites: `spi_peer` and `usart_peer` or
`uart_peer`) runs the second image's letters by name.

**The keys an image answers.** The menu, the answer to `?`, lists every
key the image holds and which all-key runs it, and `brio run <board> ?`
ends on the menu's all-key line and judges that answer by it, whatever
the marker: it is how a desk learns an image's keys. A key the image
does not hold is answered by `TestBench` itself, on one line, `unknown
letter (? for the menu)` (a suite holding a `TestBench` prints no answer
of its own, and `brio check` refuses one that does), and `brio run`
reports that at once, in those words, instead of waiting out its
time-out; `brio run --json` names in a field of its own, `ran_nothing`,
why a key ran no letter: an unknown key, an empty set, or the menu. A split part's image
may hold no letter of a set - all its letters two-board, run by name, or
none of the second set's - and an all-key with nothing to run says so,
`!! EMPTY  key <key> runs no letter in this image`, which `brio run`
reports in those words, neither as a pass nor as no run seen.

**A check that cannot run is skipped, not passed.** Where the board or
the desk does not give a check its premise - a jumper on this board not
fitted, a part without the feature, an instrument absent, never a
missing peer (which fails, above) - the letter calls
`bench.skip("reason")`, which prints `  SKIP  <reason>` and counts the
skip apart from passes and fails. A tally whose letter skipped checks
ends with the count, `-> N pass, M fail, K skipped`, and so does the
`ALL:` line; with no skips the line is unchanged. `brio run` reads N and
M as always, fails nothing for K, and prints the count.

**A letter that judges nothing fails, unless it says so.** A letter whose
tally counts no pass, no fail and no skip passes whatever the board did,
so `brio run` fails it. A letter that has no verdict to give by design -
a diagnostic, a table a person reads, a bracket a host times - says so
first with `bench.figures_only(what)`, which prints `  FIGURES  <what>`
and counts nothing; `brio check` refuses that form in a string of any
source but the bench's header, as it refuses the banner's. The rule is
the judge's and costs no image a byte;
it holds the seven suites without `TestBench` below to the same tally,
their letters delimited by their tallies.

**Waits are times, and timed windows are quiet.** `util/test_wait.hpp`
holds the waits every suite shares, over a ruler the suite names (a
free-running cycle counter whose rate is a constant whole number of
megahertz), its kernel platform and its console. A time-out is a budget
in microseconds on that ruler, or in kernel ticks, never a loop count
whose length depends on the clock and the compiler; a wait that can run
out returns whether its condition held, and the letter acts on the
answer. A letter that times something drains the console first, so
that no transmit interrupt lands inside the span, and prints its
readings after the span closes. A bound derived from the code's cost
judges only the runs the tick witness calls quiet - no kernel tick
landed inside the span - and the other runs are printed with their
figures, not judged. The header's comment states each verb's context
and limits, among them the longest budget a ruler can time (half its
32-bit range, about 44 s at 48 MHz).

**A window is judged only when it opened quiet.** The header's `TimedWindow`
puts the drain and the witness together: it drains the console, keeps
the drain's own answer, and starts the tick witness, so that its state
after the span is `quiet` (judge the run), `lengthened` (a tick landed:
print the figure, do not judge it) or `not_judged` (the drain ran out
of budget). A drain that ran out says only that the console had not
finished sending when the span opened; it never counts as quiet.
`WindowTally` counts a letter's runs by state, for the line that says
on how many quiet runs a verdict was judged.

**A number is judged with its bound on the line.** Beside the boolean
`verdict()`, which stays for what is truly boolean, a letter judges a
number with `bench.within(name, value, lo, hi, unit)`, `at_least`,
`at_most` or `equals`, and the line carries the number and the bound on
a pass as on a failure, `  PASS  <name> = <value> <unit>, bound [<lo>,
<hi>]` (the header's comment holds the whole grammar). The comparison
is exact whatever the widths and the signedness of the value and its
bounds, and each prints as given. The typed verbs take integers only, so that no image of a core without an FPU pulls in
the soft-float formatter: a fraction is judged in a smaller unit, ppm
rather than per cent. `brio run` prints these verdicts as a table with
the margin of each, and `brio run --json PATH` writes them, the summary
and any hang report to a file.

**A letter says what it owes, and where it stopped.** A letter may
declare with `bench.owes(n)` how many verdicts it gives when it runs
whole; ending with fewer counts the shortfall as failures. A `skip()`
stands for the one check it skipped, and a letter that cannot run the
rest of its checks says so with `bench.skip_rest(reason)`, which counts
every verdict still owed as skipped. While a letter runs, its key and
its count of verdicts sit in a record a reset keeps; a board that hung,
faulted or panicked inside a letter prints, at the first letter after
the reset that brings it back, `!! HUNG  letter <key> after <N>
verdicts`, and `brio run` reports it. A letter that ends the boot on
purpose says so first, in one of two words. One that ends there for good
- a stop the desk resets, a halt for a probe - calls
`bench.deliberate_end(how)`, which prints `!! DELIBERATE  letter <key>:
<how>`. One whose next boot resumes it - a leg: a software reset, a
watchdog's, a power-down whose wake is a boot - calls
`bench.deliberate_leg(how)`, which prints `!! DELIBERATE  letter <key>,
resumed at the next boot: <how>`, and the boot goes on with
`bench.resume_letter(key, pass, fail)`, which re-arms the record even
when the reset took the RAM. `brio run` fails a run in which a letter
opened and printed no tally - the board booted, stopped or hung inside
it, or a leg it declared was not resumed by the boot after - unless that
letter declared a deliberate end, which it reports. Its capture stops
on the prompt standing alone on its line, so a tally is read to its
end, `-> N pass, M fail`, whatever `--expect` names, or on a deliberate
end's line, after which the board prints no prompt in that boot; a
capture that times out inside a letter is reported as that time-out,
never as a reset. No watchdog is started per letter: a hang
that nothing resets is reported when something does - a debugger, or a
reflash through a programmer that keeps the RAM
([../probes/README.md](../probes/README.md), "What survives a flash").

**A leg resumes only after the reset it asked for.** A suite that spans
resets banks its leg in storage the reset keeps, and declares the reset
with `bench.deliberate_leg(how)` as the last act before triggering it,
the console drained after the line. A flash ends every leg: each
OpenOCD session that programs an image, through `brio flash` or an
`-upload` target, and the gdb session of a Black Magic Probe clear a
deliberate letter record after programming and before the reset that
starts the image, and keep a running one, the record of a hang
([../probes/README.md](../probes/README.md), "What survives a flash").
So a leg whose reset keeps the RAM resumes when `bench.resumes(key)`
says the last boot ended with that letter's declaration, and its
verdicts on the reset cause can fail. A leg whose reset loses the RAM -
a Standby, a power-down - banks where that reset cannot reach (backup
registers, the always-on domain) and resumes on that token and on the
wake the part's manual documents (a Standby flag, a power-down's mark),
each cited at the suite's gate; what such a gate admits is no verdict of
the resumed half, since it could not fail, and the judge's rule on a leg
no boot resumed is that check. Any other token is dropped: after a hang
the first letter run reports the hang that left it, and after a reset
that came by another way the leg is never resumed and `brio run` fails
it. Two flash paths cannot end a leg, avrdude and the ST-LINK's drive
(the probes page says why): the AVR suites resume their legs only on
the reset cause they asked for, which the UPDI reset never raises, and
a leg of an STM32G0 board flashed through its drive survives that
flash, a declared gap.

**Seven AVR suites stand outside the grammar.** `test_avr_platform`,
`test_avr_nvm`, `test_avr_nvheap`, `test_avr_tcd`, `test_avr_rtc`,
`test_avr_clock` and `test_avr_pin` print their letters in a grammar of
their own, with no `TestBench`: their letters carry no bracketed key, so
`brio run` sees no letter boundary in them and judges them by their
tallies alone - a letter that resets, stops or hangs there is not
reported as an open letter - and they leave no letter record. `brio run`
knows them by name (the suite `--app` names, or the last one flashed),
and judges them after the echo like any other. Moving them
onto `TestBench` rewrites their letters and the reset legs three of them
carry, a change of its own; meanwhile those three resume a leg only on
the reset cause it asked for, which the programmer's UPDI reset never
is.

**The suites' verdicts can be counted.** `brio census verdicts
[stratum]` reads a stratum's suites and prints, per suite and letter,
the verdicts whose numeric bound has no arithmetic written beside it,
the verdicts that cannot fail and the waits written by hand instead of
through `util/test_wait.hpp`. It reads text by heuristics its help
states, changes nothing, and its list is one to read, not a verdict:
it does not see a bound computed in another function, and it cannot
tell whether the arithmetic it finds is right.
