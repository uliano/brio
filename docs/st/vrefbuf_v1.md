# VREFBUF, versions 1, 2b and 2a2 of ST's block

This page is for a programmer choosing what a chip's converters measure
against. VREF+ is the reference rail of the ADCs and the DACs; the voltage
reference buffer is an amplifier inside the chip that can drive it at one of two
or three levels, where the board leaves the pin free. Three versions of the
block differ in one register field, the scale, and one driver serves them, named
after the oldest: `brio/st/vrefbuf_v1.hpp` ([README.md](README.md) says what a
version is). The STM32G0 carries version 1, the STM32G4 2b, the STM32H5 2a2;
what each decides around the block, its levels first, is on its page:
[STM32G0](../stm32g0/vref.md), [STM32G4](../stm32g4/vref.md),
[STM32H5](../stm32h5/vref.md).

A program includes its family's `vref.hpp`, which also holds the family's
reference vocabulary, `Ref` and `ref_mv()`, and writes `Vref`, a monostate (a
class with only static members and no objects, standing for the one block). The
smallest use is none: the buffer is off out of reset, VREF+ is an input, and the
reference is `Ref::external`, the board's rail. On a board that leaves VREF+
free, with the capacitor of the data sheet on it, an excerpt of the setup code
(`board::vref_plus` is the board file's word):

```cpp
brio::Vref::init();                                                     // the clock gate
if (!brio::Vref::enable<board::vref_plus>(brio::VrefScale::v2_5)) {     // waits for the output
    brio::Vref::disable();                                              // it did not get there
}
```

What decides correctness: **whether anything on the board drives VREF+.** Two of
the buffer's four modes drive the pin - the buffer on, and the mode called
"buffer off", which pulls the pin down to VSSA - and on a board that ties VREF+
to VDDA either fights the supply. The chip cannot tell: a VREF+ tied to VDDA and
a free one fed 3.3 V look the same to software. So the verbs that turn the buffer
on, `enable()` and `hold()`, take the board's word as a template argument and do
not compile on `VrefPlus::tied_to_vdda`, nor on a package whose table says that
it bonds the two; and the pull-down has no verb. On the STM32G0 the word is a
field of `enable()`'s configuration instead, and a false one makes it refuse;
`hold()` takes no word there, and answers false, writing nothing, unless
`enable()` left the buffer on.

## Documents of record

RM0444 Rev 6 chapter 17, RM0440 Rev 9 chapter 23, RM0481 Rev 5 chapter 31.
Driver: `brio/st/vrefbuf_v1.hpp`, over the register descriptions
`brio/st/regs/vrefbuf_v1.hpp` (VRS in bit 2), `brio/st/regs/vrefbuf_v2b.hpp`
(bits 5:4) and `brio/st/regs/vrefbuf_v2a2.hpp` (bits 6:4). Test suite:
`test/st/vrefbuf_v1_suite.hpp`.

## What the silicon does

| ENVR | HIZ | The mode |
|---|---|---|
| 0 | 1 | external reference, the state of the reset: the buffer off, VREF+ an input |
| 1 | 0 | the buffer drives VREF+; VRR rises when the level is reached |
| 1 | 1 | hold: the reference on, the pin released, its voltage kept by the external capacitor; VRR keeps its last state |
| 0 | 0 | the buffer off, VREF+ pulled down to VSSA |

**The levels and their trims.** VRS selects the level, and TRIM holds the
factory's calibration, loaded at reset. In versions 2b and 2a2 it is loaded
again at every change of VRS, until software writes TRIM; and VRS may be written
only with the buffer off. Version 1's manual says neither.

**The gate.** With its clock gate closed VREFBUF_CSR reads 0, which would be the
pull-down's code and is not the block's state: `init()` opens the gate, and
every other verb assumes it did.

## Types and verbs

| Name | Meaning |
|---|---|
| `VrefPlus` | the board's word on its pin: `tied_to_vdda`, `free` |
| `VrefScale` | the levels, the family's |
| `Ref`, `ref_mv(ref, known_mv)` | what the converters measure against, the family's |

| Purpose | Verbs of `Vref` |
|---|---|
| the clock gate | `init()`, `bus_clock()` |
| the state, read back | `enabled()`, `high_impedance()`, `ready()`, `scale()`, `external()`, `reference()`, `trim()` |
| the level, the buffer off | `select_scale(scale)` |
| the buffer | `enable<board_pin>(scale)`, `hold<board_pin>()`, `disable()` |

`enable()` waits for VRR, at most a counted number of register reads, with
interrupts on; it is refused while the buffer is on at another level, so a
program changes the level through `disable()`. It wants the supply that the level
asks for, which is the data sheet's and the program's to know. Nothing else
waits. All are setup verbs, from the main context or one active object's handler
(an active object is a brio task the kernel serves one event at a time).

## The block's offer, and what this driver takes

| The offer | Taken? | Why |
|---|---|---|
| The external reference | yes | the state of the reset; `disable()` returns to it |
| The buffer on the pin | yes, under the board's word | `enable()` |
| Hold | yes | `hold()`; it means something only after `enable()` charged the capacitor |
| The pull-down | no | a short through a board that ties VREF+, and nothing the external mode does not give |
| The level selected with the buffer off | yes | `select_scale()`, which drives nothing |
| A trim by the user | no | a write of TRIM ends the factory's loading until the next reset, and the trim is an ascending sweep against a voltmeter; no program asks for one |

## The suite

`test/st/vrefbuf_v1_suite.hpp`, no wire. **It passes on the block's model; on an
STM32H562 letter `a` passes and the other two skip themselves.** Letter `a` judges the state of the reset, each level
selected with the buffer off and the trims; `b` each level driven, the wait and
what is refused meanwhile; `c` the hold mode. **`b` and `c` need a board whose
VREF+ is free, and no bench board is one**: there they skip themselves, and the
code that would turn the buffer on is not in the image. The model
(`brio/host/sim_vrefbuf_v1.hpp`) reports a buffer turned on where the pin is
tied, and the pull-down anywhere.

```bash
(cd test && cmake --preset host && cmake --build --preset host --target test_st_vrefbuf_v1)
build-cmake/host/test_st_vrefbuf_v1
```

On a board it is the application `test_st_vrefbuf_v1` of `stm32h5/`, `stm32g4/`
and `stm32g0/`.

## Bench findings

What the chips showed is on their families' pages: the reset state, and the
trims, [on the STM32H5](../stm32h5/vref.md) and
[on the STM32G0](../stm32g0/vref.md).

## Not covered yet

Driver gaps:

- **A trim by the user**, declined in the table above.

Implemented but not bench-verified:

- **the buffer driving VREF+, its levels, VRR and hold**: a board whose VREF+ is
  free, with 1 uF on it, runs letters `b` and `c`; a voltmeter on the pin, or
  the ADC against its internal reference, judges the level.
