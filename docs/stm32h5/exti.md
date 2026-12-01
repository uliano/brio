# EXTI (STM32H5)

This document is for a programmer who wants an interrupt from a pin on
an STM32H5 - a button, an edge from a sensor, a line that wakes the chip
- or an event that ends a `WFE`. The STM32H5 keeps no interrupt in GPIO:
every edge sense, pending bit and wake-up line is the extended interrupt
and event controller's (EXTI, RM0481 ch. 18), driven by
`brio/stm32h5/exti.hpp`. `ExtInt<Pin>` is the line of one pad as a type,
`Exti` the block for a program that names a line by number.

The smallest use, the WeAct boards' user key on PC13 (pressed reads
high), an excerpt that assumes the clock is set and interrupts are
enabled:

```cpp
#include "stm32h5/exti.hpp"

using KeyInt = brio::ExtInt<brio::Pin<'C', 13>>;    // line 13, port C

void key_setup() {
    (void)KeyInt::claim(brio::PinPull::down);       // input with its pull, EXTICR -> port C
    (void)KeyInt::configure(brio::ExtiSense::rising);
    (void)KeyInt::arm(true);                        // EXTI_IMR: the line interrupts
    brio::Nvic::enable(KeyInt::irq());              // EXTI13_IRQn
}

extern "C" void EXTI13_IRQHandler() {
    if (brio::Exti::isr(KeyInt::mask).rising != 0u) {
        // post an event to the active object that owns the key
    }
}
```

The verbs answer `false` for a refusal (a direct line has no trigger, a
port the part has not got has no EXTICR code); the casts above discard
answers that cannot be false for this pad.

**The prerequisite that decides correctness: a line is one pin number
shared by every port.** PA3, PB3 .. PI3 all reach line 3, and the last
write to EXTICR decides which; nothing warns. A program that arms two
pads with the same pin number states
`static_assert(brio::exti_lines_distinct<A, B>())` and gets a compile
error instead of a quiet pad. And an edge sets a pending bit only while
the line's interrupt is unmasked (fact 4 below): a line cannot be polled
without being armed.

## Documents of record

- RM0481 Rev 6, ch. 18 (EXTI): 18.3.2 table 157 (the line connections),
  18.4 (the configurable and direct inputs), 18.4.3 (the multiplexer),
  18.5 table 158 (the masks), 18.7 (the registers).
- ES0565 Rev 9, revision X: nothing touches the EXTI itself; 2.2.32
  (LPTIM2_CH1 on line 49) is acted on in `stm32h5/lptim.hpp`.
- PM0264 Rev 8, 2.4.7.1 (exception entry: the stack frame pushed and the
  vector fetched) for what the latency contains; neither PM0264 nor the
  Cortex-M33 TRM prints the entry's cycle count.
- The device headers (`third_party/cmsis-device-h5/`): `EXTI_TypeDef`,
  the per-class `EXTI_IMRn_IM_Msk` and the `EXTI_RTSRn_RTx` bits the
  reserve reads (`stm32h5/device_tables.hpp`).

## What the silicon does

Sixteen GPIO lines, lines 0..15, each a CONFIGURABLE input (rising and
falling trigger bits, a software trigger, two pending registers, an
interrupt mask and an event mask), and on the STM32H562 41 more lines of
peripherals (table 157): the PVD on 16 (configurable), the RTC and TAMP
on 17..20, the serial blocks' and I2C's wake-ups, the LPTIMs on 38, 39
and 54..57, the USB and UCPD, the DTS on 50 and the UVM on 53
(configurable). Every line above 15 but 16, 46, 50 and 53 is DIRECT: the
peripheral keeps the flag and raises its own interrupt, and the EXTI only
wakes the system.

The inventory, each feature used or declined:

- **The port multiplexer** (EXTICR, codes 0x00 port A to 0x08 port I):
  used - `Exti::select()`, `ExtInt::select()`; a port the header does not
  declare is refused at compile time.
- **Rising, falling, both** (RTSR, FTSR): used - `ExtiSense`. No level
  sense exists (18.7.1's note).
- **Two pending registers** (RPR, FPR, write-one-to-clear): used - the ISR
  body returns the two halves apart, so a both-edges line says which edge
  came.
- **The software trigger** (SWIER): used - `trigger()`, a rising edge that
  pends only an unmasked line.
- **One vector per GPIO line** (EXTI0_IRQn .. EXTI15_IRQn on every part of
  the family): used - a handler serves exactly one line;
  `exti_vector_lines()` keeps the shared-vector families' mask argument
  meaningful.
- **The CPU event** (EMR, the EVG to the core's event input): used -
  `event()`; a `WFE` ends on it with no interrupt and no pending bit.
  Configurable lines only: EXTI_EMR2 implements only EM46, 49, 50, 53, 58
  and 59 (18.7.30) - the STM32H562 header's `EXTI_EMR2_EM_Msk`
  (0x03FFFFFF) says otherwise, and the register description is followed.
- **Wake from Stop**: used - a GPIO line in interrupt mode with its NVIC
  line enabled ends a Stop at every regulator scale (measured on line 4,
  a pad's edge made by LPTIM1's PWM: [pwr.md](pwr.md)); the Stop is
  `stm32h5/pwr.hpp`'s.
- **The third register group** (RTSR3 .. EMR3, lines 64..66 of the
  H543/H553 and H5Ex/H5Fx): used where the header declares it, through
  the reserve's pointer, null elsewhere.
- **The mux outputs to other peripherals** (exti[15:0], 18.4.3: available
  whatever IMR and EMR say): a fact for the peripherals that take them;
  no verb.
- **Security and privilege** (SECCFGR, PRIVCFGR, LOCKR): declined -
  TrustZone is off on these parts and out of this stratum.

Facts that shape the driver: the block has no clock gate and no reset in
RCC (it runs on hclk, table 155); EXTI_IMR1 comes out of reset at
0xFFFE0000 and EXTI_IMR2 with every direct line unmasked, so every mask
verb writes one bit and never a whole register; an edge that arrives
while RTSR or FTSR is being written sets no pending bit (18.7.1's note),
so a program that must not miss the first edge reads the pad after
arming.

## Types and verbs

`brio/stm32h5/exti.hpp` is the reference; in short:

- `ExtiSense` (none, rising, falling, both), `ExtiPending` (the rising and
  falling masks of one vector).
- `Exti` - `sense()`, `trigger()`, the pending reads and clears,
  `interrupt()` (IMR), `event()` (EMR), `select()` / `selected()`,
  `isr(lines)`, `release()`, and the reserve's `implemented()`,
  `configurable()`, `irq()`, `vector_lines()`.
- `ExtInt<Pin>` - the same verbs for one pad's line, plus `claim(pull)`
  (input with a pull, then the multiplexer) and `release()` (line and pad
  back to reset).
- `exti_lines_distinct<Ints...>()`, the compile-time check of a program's
  set of lines.

Contexts: the configuring verbs are read-modify-writes of registers with
no set/clear twins, setup's or an active object's; the pending clears and
the trigger are single stores, any context; `isr()` is the handler's.
Nothing waits and nothing masks interrupts.

## How to use it

A pad a peripheral already owns, watched without touching its mode -
here TIM2's output on PA0 timestamped on both edges (an excerpt; the
timer is set up elsewhere):

```cpp
using Wave = brio::ExtInt<brio::Pin<'A', 0>>;
(void)Wave::select();                           // EXTICR only: PA0 stays in AF1
(void)Wave::configure(brio::ExtiSense::both);
(void)Wave::arm(true);
brio::Nvic::enable(Wave::irq());

extern "C" void EXTI0_IRQHandler() {
    const uint32_t t = brio::CycleCounter::now();
    const brio::ExtiPending p = brio::Exti::isr(Wave::mask);
    // p.rising / p.falling: which edge, stamped t
}
```

A CPU event that ends a `WFE`, with no handler (an excerpt; the edge
comes from a peripheral while the core waits, here interrupts masked so
that only the event can end the wait):

```cpp
(void)Wave::arm(false);
(void)Wave::event(true);                        // EXTI_EMR
{
    brio::InterruptGuard guard;
    __SEV();
    __WFE();                                    // consume the event latch
    // ... start whatever will move the pad ...
    __WFE();                                    // ends at the pad's edge
}
```

## Bench findings

On the STM32H562RGT6, release build at 250 MHz from flash with the
instruction cache on, `test_stm32h5_exti` letters a b c d e f l w, 12
runs with the final image and 18 before it (the latency letter then
without its warm-up), every run `ALL: 32 pass, 0 fail`.

- Reset values: IMR1 0xFFFE0000 and EMR1 0, as 18.7.27/28 print; IMR2
  read **0x03DBBFFF**, where 18.7.29 prints 0x07DBBFFF for the H56x/H573 -
  its bit 26 is line 58, which table 157's footnotes give to the H523/H533
  and H543/H553 only, and which the header's implemented mask leaves out.
  Line 49 (LPTIM2_CH1) is unmasked at reset, ES0565 2.2.32's subject.
- A pad driven by its own output driver, a pad walked by its pull and a
  pad driven by a timer's alternate function all reach the line; analog
  mode hides the pad.
- The four senses pend exactly the bits they name; RPR and FPR are two
  registers; a masked line leaves no pending bit for an edge or a
  software trigger, and unmasking afterwards shows none (18.4.1 and table
  158 confirmed).
- One line, two ports: line 0 on PA0, then on PB0, each deaf to the other
  pad; lines 4 and 5 each enter only their own vector.
- **The latency, from the cycle before the store that raises PA4 to the
  third instruction of EXTI4's handler (two literal loads precede the
  stamp): 27 cycles, 108 ns, on every one of 20 edges in each of 30
  runs**, with the main loop interrupted in a run of NOPs. The figure contains the core's exception entry
  (PM0264 2.4.7.1: an eight-word frame stacked while the vector is
  fetched - ARM quotes 12 cycles for the M33, a figure none of the
  documents of record prints), the store's trip to AHB2, the GPIO input's
  sampling on the AHB clock (13.3.8), the EXTI's clocked stage and the
  NVIC; the parts were not measured apart. A handler whose code is not in the instruction cache enters later:
  one run of an earlier build saw 27..32, and `test_stm32h5_tim` measured
  up to 8 cycles more on a first edge after a letter that evicted the
  handler's lines - a timing that matters to the cycle warms its handler
  first.
- A `WFE` with EMR set and interrupts masked ended 25035 cycles after a
  one-pulse timer was started for an edge 25000 counts away, in every run;
  the event left no pending bit.

## Not covered yet

Driver gaps:

- The lines above 15 by name - each peripheral driver publishes its own
  (`Lptim<n>::exti_line` today); the RTC, TAMP, PVD, serial and I2C
  wake-ups are born with their drivers.
- Security and privilege (declined, TrustZone is off).

Implemented, not bench-verified:

- The STM32H562VGT6 (the 100-pin board) and port E: no run on that board
  in this lane; port E needs the LQFP100.
- The third register group (lines 64..66): exists only on the
  H543/H553/H5Ex/H5Fx, compiled by `brio check stm32h5`, no such chip on
  the desk.
- `ExtInt` inside a running kernel (an edge posted to an active object):
  the verbs are the kernel's ordinary handler calls; no letter runs it.
