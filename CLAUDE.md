# CLAUDE.md

The operating manual of this repository, for the assistant (Claude
Code loads it) and for a contributor alike: where the truth lives, what
is settled, how work is done, what is open. It does NOT duplicate the
design docs - it points at them. Personal settings (the language of the
conversation, the desk, the private notes) belong in `CLAUDE.local.md`,
which is not published.

Every edit in the files - code, comments, docs, commit messages - is in
English.

## This branch: ST's peripherals by version

On the branch `st-by-version` development is open again, on one thing:
the drivers of ST's peripherals are reorganized BY VERSION OF THE BLOCK
and no longer by family (`docs/st/README.md` is the reference: what a
version is, its parts, how it is tested). The STM32 families first; then
how far the idea reaches the CH32. The branch is an experiment until it
drives all that `main` drives; then `main` is archived and this becomes
`main`. The method, agreed with the user:

1. **The test is against the description of the hardware.** One
   description per version (`brio/st/regs/`), written from the manual and
   held against ST's headers and SVD files; one model on the PC, written
   from the manual; ONE suite, the same letters on the model and on a
   chip. No verdict depends on the core that runs it: what an operation
   costs the core is printed and fails nothing.
2. **`brio gate` decides nothing here.** An image that moved is never a
   reason to run anything: relocating code is the linker's work. What is
   run again after a change is the table of `docs/st/README.md`, "What a
   change asks for", and no more.
3. **On silicon once per version**, on any one chip that carries it, and
   not once per family.
4. **A chip's facts are its table's**: address, clock gate, interrupt
   line, DMA requests, pads. They are tested as a table, not through a
   suite of the family's own.
5. **A family's old suite is deleted** when its version's suite lands.
6. **No hunt for defects.** What is noticed in code that moves is noted
   in one list; per peripheral there is one writing, one review and one
   round of repairs, then it is closed. The pages move with the driver
   and are adapted, not rewritten.
7. **The names a program uses do not change** (`SpiHost`, `SpiClient`,
   the Request); the version's name appears in `brio/st/` alone.

Where this list and the rest of this file differ, on ST's peripherals
this list wins. The rules of the next section hold for everything else.

## brio stands still: read this before anything else

brio is left as it is: it works and it is useful. This is a pause, not an
end: development resumes when the user says so, and the FIRST thing done
then is to agree with the user on a new method, before any code, review
or board. Until that agreement these rules hold, and where another part
of this file or of the docs asks for more, THESE WIN:

1. **Nothing is opened.** No new feature, target or chapter, no review in
   search of defects, no bench round. An entry of "Open items and
   horizon", or a note that says where to resume, is not a request.
2. **A defect is what a real program meets.** A state reached only by
   argument, or only by a test that forces it, is at most documented
   where its reader will look; it opens no work. The repair of a real
   defect is the smallest that cures it, and what is noticed on the way
   is noted, not followed.
3. **Only what a change reaches is tested again**, once, on one board of
   the family. `brio gate` proves that nothing changed when the images
   are identical; an image that moved is not by itself a reason to run
   its suite, and relocated code is the linker's business. Many runs are
   for a NEW letter whose verdict depends on timing, and a run that
   passed is not repeated by a second hand.
4. **A corner that costs more than it is worth is removed, not defended.**
   A repair that adds states to a mechanism is the moment to ask whether
   the mechanism should stay.

What brio is for meanwhile is being USED: an application written on it is
what tells a defect from a possibility.

## Allowed text symbols

Only ASCII <= 127 in every file of the repo (code, docs, this file).

## Where the truth lives

- `README.md` - brio's shopfront: the problem and the reader, the
  execution model, a snippet from a maintained teaching example, the
  layering, the target table (`supported` / `in bring-up`: the ONE place
  a platform's maturity is stated) and the way into `docs/learn/`. No
  history, no bench apps.
- `docs/README.md` - the map of the documentation, who it is written for
  and its rules (the shape of a peripheral document, the two "Not
  covered yet" lists, no history, no bench apps, how an example and a
  claim about an operation are written).
- `docs/learn/` - the learning route for an embedded programmer who
  knows C and may know no C++ and no active objects: the first program
  read in stages over `blink`, the workflows with every step's
  verification status, the task guides. It teaches from applications
  that exist; an example it lacks is a stated gap.
- `docs/design/*.md` - the target-independent design, by intent: WHY and
  contracts. `overview.md` (philosophy, the governing rule, the layering,
  the style, "a driver is written from its chapter", "a contract's unit
  is the run") is the entry; each page says in its first paragraph what
  it decides; `benchmark.md` is the instrument a driver's cost is read
  with.
- `docs/<target>/` - one folder per target, mirroring `brio/<target>/`,
  plus one per stratum that is not a target (`cortexm/`, `qingke/`,
  `pl011/`, `pl022/`, `dw_apb_i2c/`, `st/`, `devices/`). `README.md` is the operational page (toolchain, board,
  probe, debugger, quirks) and carries the DOCUMENT MAP, where the state
  of the driver work is read; beside it one document per peripheral. The
  public voice names a silicon by its PART and never by an ordinal, and
  no desk letter appears outside private/.
- `docs/boards/`, `docs/probes/` - one page per board and per probe;
  the BOARD FILES `boards/<type>/board.hpp` state the same assemblies'
  facts to the compiler (namespace `board`, chosen by the build, never
  by the app). THE DESK - which board is plugged in where, the
  incidents - is `private/`, a git-ignored nested repository:
  `bench_boards.py` (the manifest), `bench.md` (the diary), `TODO.md`,
  `briefs/`, `memory/` (the assistant's memory).
- `docs/<target>/vendor/README.md` - the data sheets, manuals and errata
  by document number and the chapters used; PDFs are local and
  git-ignored; cite by SECTION ("DS40002247B 16.5.2"), never by page,
  and check a PDF's revision before trusting it.
- Headers - the canonical API reference; a header's comment explains the
  concurrency model and the WHY of each tradeoff. This file holds no
  inventory of them.

Any change that alters a documented decision updates the matching doc in
the same change; docs say today's truth only; new decisions go into
`docs/design/`, not here. This file has no decision log.

## The project

`brio` (`brio/`) is a header-only C++23 (gnu++23) framework - bar the
one source file of its runtime - for bare-metal MCUs built around a
cooperative active-object kernel, written clean-room after Samek's book
(never the QP source). One flat namespace `brio`; one directory per
STRATUM under `brio/`; includes carry the stratum prefix
(`#include "avrxt/usart.hpp"`). A stratum includes only what lies below
it: the kernel includes nothing of brio, util/ includes kernel/ and
never a target, no target include leaves the target strata, and the
kernel never knows which silicon it runs on. What each stratum holds is
its headers' business and its documents' (`docs/<stratum>/README.md`);
here is the roster alone.

| stratum | what it is |
|---|---|
| `kernel/` | the AO kernel: Platform concept, queues, FSM, post/publish/reply, the two loans, time events, `Tenuto`, panic |
| `rt/` | the runtime every 32-bit image compiles (memcpy and kin, abort): libgcc, no C library |
| `util/` | services over the kernel: streams, benchmark, rings, bus arbiter and vocabularies, NV heap and journal, power, meters, USB device stack, test-bench grammar |
| `gfx/` | drawing, pure and kernel-free |
| `devices/` | what sits OFF the chip over a link the chip provides (DCS panels, 24Cxx EEPROM); never includes a family |
| `cortexm/`, `qingke/` | the CORE strata a Cortex-M or QingKe family includes after its device header |
| `pl011/`, `pl022/`, `dw_apb_i2c/` | the IP STRATA: a peripheral design written once over a traits type the family supplies; born at the SECOND family whose register description is IDENTICAL |
| `st/` | ST's peripherals BY VERSION of the block, one driver each over a table every family writes; which blocks are here is the table of docs/st/README.md |
| `wch/` | the same for WCH: a version only its CH32 carry, and what those families add to a version of `st/`, which drives every CH32 block that is ST's |
| `avrxt/` | AVR DA, DB and EA over the AVRxt core; bench chips AVR128DB48, AVR128DB64, AVR128DA48, AVR64EA48 |
| `samc21/` | SAM C21, Cortex-M0+; bench chip ATSAMC21J18A |
| `stm32g0/` | STM32G0, Cortex-M0+; bench chips STM32G0B1RE and STM32G0B1CBT6; compiles on all twelve G0 headers |
| `stm32f4/` | STM32F4, Cortex-M4F, hard-float; bench chips STM32F429ZI, F446RE, F411CE, F469NI |
| `stm32h5/` | STM32H5, Cortex-M33, hard-float, Non-secure aliases (TrustZone off); bench chips STM32H562RGT6, STM32H562VGT6 and STM32H523CET6 |
| `stm32g4/` | STM32G4, Cortex-M4F, hard-float; bench chip STM32G474CEU6; compiles on all thirteen G4 headers |
| `ch32v00x/` | CH32V006 and CH32V003, QingKe V2, RV32EC, no vendor header, WCH's gcc |
| `ch32vx03/` | CH32V203 and CH32V303, QingKe V4B and V4F, two ISAs and ABIs |
| `ch32x035/` | CH32X035 and CH32X033, QingKe V4C: one die in seven packages |
| `rp2040/` | RP2040, dual Cortex-M0+, a kernel per core |
| `rp2350/` | RP2350: a Cortex-M33 pair OR a Hazard3 pair, the architecture an axis of the build, every suite written once and run twice |
| `host/` | the native target: the host platform and the chips made of RAM, the shared-memory display and panel, the gfx reference renderer |

Names are claims: a stratum is named for exactly the family it has been
proven on and widens only when a real chip proves it shares the stratum.
ONE NAME PER ARCHITECTURE on three axes: `brio/<arch>/` (stratum),
`docs/<arch>/` (docs), `<arch>/` (the build project); chip precision
lives in preset names, per-chip ld/svd files and the `*_MCU` cache
variables. A core or IP stratum is factored at the SECOND family that
carries the block, every image byte-identical before and after, never
earlier: Hazard3 is not a QingKe, so the RP2350's RISC-V core file stays
its own until a second family of that shape earns one.

## Governing rule and stability hierarchy

**Nothing is settled.** Reusing existing code is fine only while it
does not limit the design above it; when a limitation can be overcome
by rewriting what sits below, the rewrite wins. Every stage of work
requires critical analysis at ALL levels of the stack, not just the
one being added.

Within that, three levels of stability guide how much a change should
disturb:

- **kernel ideas** - fairly stable: the AO contract (`Event`, `queue`,
  `init`, `dispatch`), value events per-AO variant, the two loans
  (`Lease::dispatch` / `Lease::reply`), post/publish/reply, priority =
  pack order, timers post events, panic breadcrumb, Platform concept,
  TWO CONTEXTS AND ONE BOUNDARY (ISR over main, and an ISR body runs to
  completion too - no interrupt nests over another, on any target;
  design/kernel.md section 1 and the platform promise in section 11);
- **util/ services and target drivers** - important, here to stay,
  but expected to change (possibly radically) as targets are added;
- **apps** - of two kinds. BENCH APPS (suites, probes, consoles, the
  experiments' halves) are incidental test tools that will not survive
  in their current form: nothing in the foundations or their docs may
  depend on one, and each documents itself in its own header comment.
  MAINTAINED TEACHING EXAMPLES (`blink`, in every project that builds
  it) are applications the documentation reads and explains: a stable
  documented purpose, compiling on every preset of their project, re-read
  and their pages moved in the same change when an API they use
  changes. A new teaching example is written and compiled here, on the
  desk, before any page describes it.

## Working discipline (for development, once it resumes)

This is the method the work was done with. It is to be agreed anew before
development resumes; until then the rules of "brio stands still" win over
it wherever the two differ.

The failure mode to guard against is EFFORT PARSIMONY: solving the one
concrete problem on the bench chip instead of building the framework.
It produces drivers that do not compile on half the family, docs marked
complete that list their own gaps, and false comments justifying wrong
restrictions.

Its twin is DERIVATION BY COPY: a new chip's engine written from the
nearest existing stratum's, its shape justified by a chip it no longer
runs on. It produces drivers that pass every suite while running a FIFO
one entry deep, programming a DMA channel whole for every block, keeping
one SPI frame in flight over a FIFO that holds more - and measured rates
several times slower than the wire filed as facts instead of findings.
The definition of done judged behaviour and never cost, so nothing
caught it. The antidote to both, in practice:

- **Framework, not application.** The target is the whole AVR DA/DB
  range (and future targets), the AVR128DB48 is only the test vehicle.
  Cover the chapter's FULL option space - every instance, mode, route
  from the register description, both errata documents (DB
  DS80000915F and DA DS80000882C differ). Leave something out only
  knowingly and declare it in the doc's "Not covered yet".
- **Silicon, not sibling.** The SURFACE (task names, the Request, the
  verbs, the events) is copied between strata on purpose; the ENGINE is
  written from THIS chip's chapter, starting from the inventory of what
  the silicon offers that bears on cost (FIFOs, DMA, idle-line edges,
  byte counters, set/clear aliases, timer widths, the instruction
  fetch), each item used or declined with its reason in the document. A
  comment justifies an engine choice from the manual's section, never
  from "as the other strata do". The vendor's library is read BEFORE the
  engine is written, as the oracle of shape and cost. The hot path is
  read in the release disassembly; a critical section covers the
  decision, never the work. Byte identity proves that a change moves
  nothing; it is never the reason a better default stays off. The unit
  of a contract is the run. None of this fixes an answer: it forbids
  choosing without asking. Full text: design/overview.md, "A driver is
  written from its chapter" and the bullets after it.
- **Definition of done for a driver**: (1) a systematic pass over the
  chapter's register description and errata; (2) a smoke TU compiled for
  every package (no hardware; the command is in overview.md), `brio
  check` then LINKING every app on every preset of the family; (3)
  negative tests: what must be refused must FAIL to compile; (4) the
  `test_<target>_<subject>` suite on the bench, what a PEER can judge
  judged by the desk partner's peer; (5) `brio prose` clean over the
  files touched, and `brio gate` for every change that claims to move no
  image; (6) the silicon's offer inventoried in the document; (7) THE
  COST of every transport and engine (cycles per byte or frame,
  interrupts per byte, cycles masked) counted in the release
  disassembly, measured by a suite letter and stated beside the wire's
  or the bus's figure, a rate far from it explained or listed as a gap;
  (7b) for a driver with DMA, UNDER CONTENTION: a letter under the
  chip's worst public DMA load judging bytes, interrupts and answer, ten
  to twenty runs (drivers not yet touched since this rule are listed in
  private/TODO.md); (8) THE WRITING judged by a cold reader and a fact
  check by someone who did not write it, a copied snippet compiled in
  its stated context, a check not run stated with its handoff (the
  details: design/overview.md, "A driver's definition of done", and
  docs/README.md, "Writing is reviewed two ways").
- **Definition of done for a test letter**: (1) every verdict's bound is
  DERIVED, its arithmetic written beside it (the instrument's
  resolution, the clocks' error and wander, the quantization) - a bound
  chosen by eye is an intermittent waiting to happen; (2) a new letter,
  or one whose verdict changes, runs MANY times (ten to twenty) before
  it is called green, and a letter judging a rare event states the rate
  it observed; (3) test code is held to the driver's standard: waits,
  time-outs and pad hand-overs go through shared, reviewed helpers
  (`brio/util/test_wait.hpp`), not loops written anew in each suite (a
  counter that wraps on a time-out, a pad given back without its pull, a
  selection helper that stops inlining - each made a verdict lie).
- **Package variability**: the device header is the authority; the rule
  is overview.md's "Package variability, the pattern" (model code:
  tcb.hpp, pin.hpp, evsys.hpp).
- **Never state what is not enforced**: a fact in a doc or comment
  either has a guard in the code or sits in "Not covered yet".
- **Docs are a reference for the CURRENT version** (rules:
  docs/README.md): no history, no dates, no work narrative, no bench app
  names (test suites as apparatus and maintained teaching examples
  excepted), no banner; doc and code move in the same change.
- **Docs and header comments are written for the reader, not the
  author**: an embedded programmer who knows C and microcontrollers and
  may know no C++ and no active objects. Purpose and behaviour before
  mechanism; every term of the project's own defined where it first
  appears; an example a reader may copy obeys the contracts it teaches;
  a claim about an operation ("never waits", "safe from any context") is
  read through the helpers on its path. The full rules are
  docs/README.md's. A comments-only edit is proved by `brio gate` (whole,
  or `--tokens`), and `// build:` lines and every other comment a tool
  reads are never touched by an editorial pass. THE MODELS, read before
  writing: a page of the learning route (`docs/learn/introduction.md`), a
  design page (`docs/design/kernel.md`), a target's operational page and
  a peripheral document (`docs/stm32g0/README.md`,
  `docs/stm32g0/usart.md`), a header's opening comment
  (`brio/stm32g0/usart.hpp`, `brio/kernel/tenuto.hpp`) and an internal
  comment made readable (`brio/kernel/event_queue.hpp`).
- **When every variant of OUR code fails on the bench, consult the
  vendor's reference implementation - as an ORACLE, never as a source.**
  The trigger is a written list of measured variants all failing the
  same way, not an impression. Then, in order: read the vendor's
  sequence against ours; if reading does not discriminate, run a test on
  the vendor's library ALONE on the SAME board; if it passes, bisect to
  the ONE difference and record it with its reason in the driver and the
  document, never the vendor's code or shape; if it fails too, it is the
  silicon or the board. No erratum is no evidence (overview.md has the
  full form).
- **When the user refines the method, write it to memory in the same
  session** - the next context must start from the agreed method, not
  regress to the instinctive minimum.
- **Commit messages speak the public voice**: the change and its
  verification (the family checks, the host tests, the gate's count and
  its movers, the suites re-run) - never a desk position, an ordinal
  silicon or a chronicle; what happened on the desk goes to the private
  diary.

## Standing style rulings

Types PascalCase, functions/constants snake_case; private members
trailing underscore; no `Ao` suffix on AO class names; queues speak
push/pop (take, hold and release for an element handed over in place); `std::optional` returns instead of bool + out-param; no
`*_from_isr` API doubling; no redundant `inline` on in-class
definitions; concepts instead of virtual interfaces; use the
freestanding libstdc++ (variant, optional, span, concepts, bit,
expected...) instead of hand-rolled traits; C++26 features already in
gcc 16 may be used when genuinely needed (bump the -std flag then).
Explicit-size integer types for every stored or exchanged value;
arithmetic that can exceed 16 bits names its width (UL literal,
explicit-width accumulator, cast on an OPERAND never on the result) -
`int`/`auto` stay fine for ephemeral locals; native tests run under
non-recovering UBSan. Handlers dispatch with `brio::match(e,
lambdas...)`. Drivers expose
ISR handler BODIES (`[[gnu::always_inline]]`), the app binds the
vector - vector names never appear in portable code. No `#ifdef` where
a template/concept boundary can do the job - and where only the
preprocessor can ask (does this vendor macro exist?), a probe that
yields a VALUE lives in the family's device-tables header
(samc21/device_tables.hpp), never in a driver; a driver keeps `#ifdef`
only to select per-instance CODE (full text in overview.md
"Generalization rule"); no target includes outside
the target strata; the kernel must never know which silicon it runs
on. Apps never touch registers (PORTx/VPORTx/peripheral structs live
only in target drivers; the ISR vector binding is the one vendor glue an
app may contain). Full text: `docs/design/overview.md`.


## Open items and horizon

A record while brio stands still, not a queue. Roughly ordered by
proximity. None is a decision yet; each gets its
home in `docs/design/` when taken. The state of every stratum is the
target table of `README.md` and its `docs/<stratum>/README.md` (the
document map and the gap lists); the running log and the decisions
posed to the user are `private/memory/`'s. One line per entry.

- **The harmonization pass**: the public/private cut's last pieces, then
  a first public release with a fresh root at tag 0.1, the development
  history kept whole in a private archive.
- **The first portable example application** (an ILI9481 display over
  SPI, or an MCP47CVB22/MCP3550 DAC-ADC loop): target-free logic, one
  thin board file per target; chapter one of a learning track.
- **The display stack** (design/gfx.md, "The command tier"): the tiled
  shape, the touch and the black pill against the glass come next.
- **The CH32V00x stratum's second part**: the CH32V003F4P6, the second
  and last part, tier open (docs/ch32v00x/README.md).
- **The STM32F4 stratum**: supported on four boards (docs/stm32f4/
  README.md); Tenuto only, Rubato and BASEPRI another type and day.
- **The STM32H5 stratum**: supported on three WeAct boards (two
  STM32H562, one STM32H523), chapters and gaps in docs/stm32h5/README.md.
- **The STM32G4 stratum**: in bring-up on the STM32G474CEU6 (platform,
  clock static and dynamic, pins, console); gaps in docs/stm32g4/README.md.
- **The RP2040 stratum**: supported on two boards, a kernel per core
  (docs/rp2040/README.md; design/kernel.md section 12).
- **The RP2350 stratum**: in bring-up, written once and run twice (M33
  and Hazard3); gaps in docs/rp2350/README.md.
- **The NV stack reviewed as a whole**: which programs need a
  flash-backed store; until then no FlashMedia on the STM32F4 and no
  heap or journal on the RP2350. Stalled by the user's call.
- **The CH32V203/CH32V303 stratum**: supported on the CH32V203C8T6, the
  CH32V303VCT6 in bring-up; decisions for the user (the FPU tax under
  ilp32f, the kept PWR_CTLR copy, the manual's V2.5) in
  docs/ch32vx03/README.md.
- **The CH32X035 stratum**: in bring-up on the CH32X035F8U6
  (docs/ch32x035/README.md), then one chapter new to brio by the user's
  pick (the USB PD sink, or the host/device controller as the console).
- **The optimization rounds after the retrospective review**: the
  rounds are done (memory's critical-review note); what remains is
  `benchmark.md`'s skeleton table re-measured whole and a recovery
  session on the parts the rounds did not run.
- **Test consolidation per platform** when its chapters are closed: a
  two-level TestBench (groups over letters), one logical unit on the
  host side, an .md per unit, sized by the family's smallest chip.
- **Queued**: the SAM's CAN (the second FD controller design/can.md
  waits for), the energy experiment's G0 instance, Multislope.
- **Borrowed, phase 2 (debug epoch)**: an 8-bit lender epoch in debug
  builds would panic a stale loan; built with the first host test that
  simulates preemption.
- **HSM**: the FSM contract is HSM-ready (`unhandled` = future
  bubble-to-parent); built only when a real AO demands it.
- **A watchdog keeper**: a util concept born with the first portable
  program that keeps one (design/kernel.md's table).
- **QK-style preemption (far horizon)**: a second kernel type, `Rubato`,
  chosen per board file, the AO contract unchanged; the discipline kept
  now: AOs share nothing but events.
- **C++ modules: considered, not now**; revisit with the board files.

## Build, test, debug (the must-knows)

```bash
# Sibling CMake projects, PEERS (none is the repo root): one per target
# plus test/. cmake presets resolve against their own project dir -
# run cmake FROM that dir (or let bin/brio do it).
(cd test  && ctest --preset host)                                  # host tests (doctest); no hardware needed
brio check avrxt [name]         # every smoke TU compiles for all 11 DA/DB/EA packages; neg/ TUs must FAIL
brio check samc21 [name]        # same for the samc21 stratum (E/G/J 18A headers)
brio check stm32g0 [name]       # same for the stm32g0 stratum (ALL TWELVE G0 headers, x1 + x0)
brio check ch32v00x [name]      # same for ch32v00x (util_all.cpp = the whole of kernel/ and util/ through WCH's gcc 15.2)
brio check ch32vx03 [name]      # same for ch32vx03 (thirteen parts under TWO ISAs, both HPE ways)
brio check ch32x035 [name]      # same for ch32x035 (seven parts, both HPE ways)
brio check rp2040 [name]        # same for rp2040 (one chip: every header's verbs, util_all.cpp)
brio check stm32f4 [name]       # same for stm32f4 (ALL TWENTY-THREE F4 headers)
brio check stm32h5 [name]       # same for stm32h5 (ALL TWELVE H5 headers, the H562/H563 per package read)
brio check stm32g4 [name]       # same for stm32g4 (ALL THIRTEEN G4 headers, the G474 once more per package)
brio check rp2350 [name]        # same for rp2350: every TU built four times (Cortex-M33 and Hazard3, QFN-80 and QFN-60)
brio check all                  # every stratum side by side within one job limit ($BRIO_JOBS or the core
                                # count); each ends with the noinit, link, vector, vector-needs and
                                # external guards and the shared-word and clock lints (header of cli/check.py)
brio fit [stratum|all]          # that build alone, and the census of each image's flash and RAM, by margin
brio census verdicts [stratum|all]   # the verdict census: unjustified bounds, verdicts that cannot fail, hand-written waits
brio prose [paths...]           # the prose net: no dates/process words/Doxygen tags in comments and docs, every cited path exists, ASCII only
brio gate [--against REF]       # THE BYTE-IDENTITY GATE: every release preset's images, reference vs working tree, movers named
brio gate --tokens [--strings] FILE...   # a source token-identical to REF? - the gate for a comments-only claim
(cd avrxt && cmake --build --preset avr128db48-release --target <app>)
(cd avrxt && cmake --build --preset avr128db48-release --target <app>-upload)  # flash (Atmel-ICE, UPDI)
(cd avrxt && cmake --build --preset avr128db48-debug --target <app>)           # debug build, then F5
(cd samc21 && cmake --build --preset samc21j-release --target <app>)
(cd samc21 && cmake --build --preset samc21j-release --target <app>-upload)     # flash (OpenOCD, SWD)
(cd stm32g0 && cmake --build --preset stm32g0b1re-release --target <app>)
(cd stm32g0 && cmake --build --preset stm32g0b1re-release --target <app>-upload)   # flash (OpenOCD, ST-LINK)
(cd ch32v00x && cmake --build --preset ch32v006k8-release --target <app>)
(cd ch32v00x && cmake --build --preset ch32v006k8-release --target <app>-upload)   # flash (WCH's OpenOCD fork)
(cd ch32vx03 && cmake --build --preset ch32v203c8-release --target <app>)
(cd ch32vx03 && cmake --build --preset ch32v203c8-release --target <app>-upload)   # flash it: `reset run` does NOT start the program here, `reset halt` + `resume` does
(cd ch32vx03 && cmake --build --preset ch32v303vc-release --target <app>)          # the V4F, ilp32f
(cd ch32x035 && cmake --build --preset ch32x035f8-release --target <app>)
(cd ch32x035 && cmake --build --preset ch32x035f8-release --target <app>-upload)   # flash, `reset halt` + `resume`
(cd rp2040 && cmake --build --preset rp2040-release --target <app>)
(cd rp2040 && cmake --build --preset rp2040-release --target <app>-upload)       # flash (OpenOCD, CMSIS-DAP)
(cd stm32f4 && cmake --build --preset stm32f429zi-release --target <app>)
(cd stm32f4 && cmake --build --preset stm32f429zi-release --target <app>-upload) # flash (OpenOCD, ST-LINK)
(cd stm32h5 && cmake --build --preset stm32h562rg-release --target <app>)
(cd stm32h5 && cmake --build --preset stm32h562rg-release --target <app>-upload) # flash (the H5 OpenOCD build), connect under reset
(cd stm32g4 && cmake --build --preset stm32g474ce-release --target <app>)
(cd stm32g4 && cmake --build --preset stm32g474ce-release --target <app>-upload) # flash (OpenOCD, CMSIS-DAP), connect under reset
(cd rp2350 && cmake --preset rp2350-arm-release)                                 # configure (once, or after adding an app)
(cd rp2350 && cmake --build --preset rp2350-arm-release --target <app>)          # Cortex-M33
(cd rp2350 && cmake --build --preset rp2350-riscv-release --target <app>)        # the SAME source, Hazard3 RISC-V
(cd rp2350 && cmake --build --preset rp2350-arm-release --target <app>-upload)   # rescue over the debug port, program as core 0 of the Arm pair, reset run
# an app kept OUTSIDE the tree: BRIO_MCU, cmake/brio.cmake before project(), brio_add_app() (docs/learn/own-application.md)
# every -upload target: -DBRIO_PROBE=<kind>, -DBRIO_PROBE_SERIAL=<serial> at the configure (cmake/probe.cmake)
# apps are auto-discovered from <project>/src/apps/*.cpp at every configure (a new app or a changed "// build:" line)

# The bench and the repository have ONE command, bin/brio (put bin/ on
# the PATH); its guts are the cli/ package. The verbs:
brio list                  # serial devices, USB probes, the bench manifest
brio flash adb.1 test_avr_pin  # cmake --build --target <app>, then avrdude/UPDI
brio flash sc21.1 test_samc_uart # ... or OpenOCD/SWD - the BOARD TYPE decides both
brio flash gb1 console     # ... or OpenOCD/ST-LINK (a Nucleo in the example manifest)
brio flash w203 --elf PATH # an ELF kept outside the tree, no build, same programmer path and resets (never a bare OpenOCD line: docs/probes/wch-link.md)
brio run sc21.1 z          # drive the console, judge "ALL: N pass, M fail" (--json PATH: typed verdicts and hang reports)
brio run r2350.rv.u a      # a VIEW: the same board built for Hazard3, its USB console
brio console adb.1         # device path + speed, for your own monitor
brio duo adb.1:a adb.2:script.txt  # instrument peer scripted, then the DUT
brio stress --letters ...  # the host end of the UART suites
brio partner "supply"      # a line for the harness's partner, by hand (docs/boards/harness.md)
brio fuses adb.1 bootsize=128  # read/write fuses over UPDI (provisioning: survive reflash)
# A board's NAME is <family><board>[.<n>][.<view>]: the family one letter
# (a AVR, s SAM, g STM32G0, f STM32F4, w WCH QingKe, r Raspberry Pi), the
# chip's short mark, a number only to tell identical boards apart, then a
# view (u its own USB console, rv the other architecture, c1 a second
# core's console). Grammar: cli/bench/common.py; examples: cli/bench/bench_boards.py.
```

- The multi-board bench, three separate concerns (detail:
  `docs/boards/README.md`): BUILD = one CMake target per app x board TYPE
  (`// build: boards = db28,db32,db48` in the app header; `db48` is the
  default when absent; `// build: groups = abg,cdf` splits a suite into
  one image per group on a board type its project lists as splitting;
  `groups.<board type> = ...` on that type alone), IDENTITY = the
  manifest `cli/bench/bench_boards.py` (which board sits where, its
  console by `/dev/serial/by-path`, its programmer), ORCHESTRATION =
  `bin/brio`. Never a target per physical board. `family_probe` carries
  the matrix and is the first firmware for a new board.
- Toolchains, each by absolute path, never a system-packaged one:
  avr-gcc 16.2 at `/sw/avr`, arm-none-eabi-gcc 16.2 at
  `/sw/arm-none-eabi`, riscv32-unknown-elf-gcc 16.2 at
  `/sw/riscv32-unknown-elf` (the RP2350's Hazard3 half, with GCC's fix
  for PR target/126454; NOT WCH's compiler, which the two QingKe
  families use), WCH's gcc at `/sw/wch-riscv`, and four OpenOCD builds
  under `/sw` (which drives which board and why: docs/probes/README.md,
  "Which OpenOCD"). Recipes: `/sw/src/build-*.sh`.
- Never add `-mrelax` on AVR (PyAvrOCD refuses the ELF). No `-flto` and
  no `-DF_CPU`: the clock rate has one truth, `Clock::hz`; use
  `brio::delay_us(clock, us)`.
- AVR specifics (Atmel-ICE AVR port, PyAvrOCD and its one free
  breakpoint, `-fno-inline` for line breakpoints, the bench board's
  crystal and console): `docs/avrxt/README.md`. Full detail otherwise:
  `docs/host/README.md`, `docs/boards/README.md`, `docs/probes/README.md`.

## Layout

The repo root is not a CMake project: the builds are sibling CMake
projects, PEERS, one per target plus `test/` and `host/`. Every CROSS
project has the same shape - `CMakeLists.txt` (app auto-discovery: one
`main()` per `src/apps/<app>.cpp`, each app's `// build: <option> =
<value>` header lines read at configure), `cmake/family.cmake` (the
image recipe, reached from outside the tree through `cmake/brio.cmake`:
`<project>_add_app()`, the post-build files, a per-app `-upload` target
and `brio_add_app()`), `CMakePresets.json` (a preset pair per bench chip
x {release, debug}, binaryDir under `build-cmake/`),
`cmake/toolchain-*.cmake`, `ld/<part>.ld`, `src/apps/`, `src/glue/` (the
crt) and `svd/`. A project's particulars are in its
`docs/<target>/README.md` and its CMake comments; two decide a rule: the
GROUP axis (`// build: groups = ...`) splits a suite into one image per
group on the smallest parts (CH32V003, the CH32V203's 32 KB parts, G031K8,
SAM C21, every CH32X035 part, AVR64EA48, whose images are held to the
ATmega4809's 48 KB and 6 KB), and `rp2350/` is THE ONLY PROJECT WHOSE AXIS
IS THE COMPILER (two toolchain files, two configures of the same sources).

| path | what it holds |
|---|---|
| `brio/` | the framework, one directory per stratum; the headers' comments are the reference |
| `boards/` | the board files `boards/<type>/board.hpp`: the assembly's facts as constants in namespace `board`; above the target strata, never included from `brio/`; an application outside the tree names its type with `BRIO_BOARD` |
| `cmake/` | `brio.cmake`, the entry point of an application kept OUTSIDE the tree (docs/learn/own-application.md); `probe.cmake`, the probe an `-upload` target programs through |
| `host/` | the host's own programs, which RUN rather than run and exit (first: `supply_panel`) |
| `test/` | the host test project (native g++, non-recovering UBSan): one ctest entry per `test_*/main.cpp`, Python cases, the family fixtures `family_<stratum>/` with `neg/` TUs, `external_app/` and `vector_needs/`; `st/` the one suite of each version of an ST peripheral, run by `test_st_<version>/` on the model and by the app `test_st_<version>` on a chip; `st/nets_<family>.hpp` the jumpers of each STM32 board, checked by the app `test_st_harness`; `partner/` the roles of the harness's fixed board, an RP2350B, judged on its PIO's model by `test_partner/`, `test_partner_i2c/` and `test_partner_engine/` (its lines, its engine, its watch), its program `rp2350/src/apps/partner.cpp`; `st_registers/` the descriptions held against ST's headers and SVD files; `st_tables/` the STM32 tables of pads and DMA requests held against ST's data; `wch/` and `wch_registers/` the same two things for the CH32, WCH's headers read from `$BRIO_WCH_HEADERS`, outside the tree |
| `third_party/` | vendored, licensed: doctest, the SAM C21 DFP, ST's cmsis-device-g0, -f4, -h5 and -g4, a digest of ST's pin data and DMA request numbers (`st-pin-data/`), ARM's CMSIS-Core, the pico-sdk's device descriptions - never the SDK runtime |
| `bin/brio`, `cli/` | THE ONE COMMAND of the bench and the repository; `cli/bench/` the verbs that need a board |
| `experiments/` | one self-contained directory per cross-cutting bench experiment; `docs/` never references one |
| `docs/`, `private/` | the documentation (README = map + rules); the desk (git-ignored nested repository) |

Build artifacts: `build-cmake/<preset>/<app>.elf`, `.hex` (`.bin` on the
ARM projects), `firmware-<app>.map` and `<app>.lst`; host test binaries
in `build-cmake/host/`; the app rosters in `build-cmake/`.
