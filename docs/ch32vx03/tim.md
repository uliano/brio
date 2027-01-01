# The timers (CH32V203 and CH32V303)

The timers of these parts are version 1 of ST's block, and their driver and
their document are the version's: **read [../st/timer_v1.md](../st/timer_v1.md)
first**, for what the silicon does, the functions, the tasks, the examples and
what a CH32 does otherwise ("On a CH32"). This page holds what the CH32V203 and
the CH32V303 decide around the block: which timers a part has and what each is,
the clock they count, their pads, vectors, internal triggers and DMA requests,
the capture of both edges that some CH32V303 have, and what was measured on each
part.

A program includes `ch32vx03/tim.hpp` and writes `Tim<n>` (n = 1..10 where the
part has the timer; one it has not does not compile), `TimPad<pad>` and the
tasks. The smallest use, a PWM on TIM3's channel 1 at about 1 kHz:

```cpp
using Lamp = brio::TimPwm<brio::Tim<3>, 0, 1000>;
constexpr brio::Pad pad = brio::tim_channel_pad(3, 0, 0);   // PA6 in column 0
brio::Tim<3>::init();
(void)brio::Tim<3>::remap(0);
brio::TimPad<pad>::claim();
(void)Lamp::setup(143);          // 144 MHz / 144 / 1001 = about 1 kHz
Lamp::duty(250);
```

Four facts of this page decide whether a program works:

- **The clock task first** (`SysClock::init()`, [clock.md](clock.md)): the 143
  above is 144 MHz's arithmetic. `Tim<n>::clock_hz(clock)` gives the rate from
  the clock's type, which must be a static one.
- **The pads are columns**: `remap(code)` moves all of a timer's signals
  together, and answers false for a column this device class or this package has
  not got.
- **No verb enables an interrupt line of the core.** `interrupts(mask, true)`
  sets the timer's own enables; the program calls `Pfic::enable()`
  ([pfic.hpp](../../brio/ch32vx03/pfic.hpp)) and binds the vector with
  `BRIO_CH32_VECTOR(name) { ... }` under the startup code's name for it
  (`tim1_up_handler`, `tim3_handler`), or with `BRIO_CH32_VECTOR_FLOAT` where
  the body computes in floating point on a CH32V303 ([platform.md](platform.md)
  has the bindings). A vector left unbound is a spin loop with no message.
- **A DMA request is raised on a fixed channel** ([dma.md](dma.md)), and while a
  DMA channel is enabled the kernel does not sleep ([sleep.md](sleep.md)).

## Documents of record

The CH32F/V20x_V30x_V31x reference manual V2.3
(chapter 14 for the advanced-control timers, chapter 15 for the
general-purpose ones, chapter 16 for the basic ones, 9.5.1 and table
9-2 for the vectors, 3.3.1 for what the counter counts, 10.2.11 and
tables 10-15 to 10-22 for the pads, tables 11-2 to 11-6 for the DMA
requests), the CH32V203 datasheet V2.8 (table 2-1 for which timers a
part offers, 3.2's pin tables for which of their pads a package brings
out) and the CH32V303/305/307/317 datasheet V3.5 (table 2-1-1, 3.2's
pin tables and 3.3's table 3-4). Ours are the CH32V20x_D6 device class
for every part up to the CH32V203C8, CH32V20x_D8 for the CH32V203RB and
CH32V30x_D8 for the four CH32V303 (a device class is the reference
manual's name for the group of parts its per-class notes speak of; the
part table states each part's).

Code: [brio/ch32vx03/tim.hpp](../../brio/ch32vx03/tim.hpp), the family's table
of facts and the names, over [afio.hpp](../../brio/ch32vx03/afio.hpp), which has
the columns of pads. Family fixture: `test/family_ch32vx03/tim.cpp` and its
siblings, and the units that must not compile, under `brio check ch32vx03`. Test
suite: the version's, `test_st_timer_v1`, which no CH32 has run; the wires it
wants are in the opening comment of
`ch32vx03/src/apps/test_st_timer_v1.cpp`.

## The instances

- **The datasheets' tables say which timers a part offers.** Every
  CH32V203 and the two 128 KB CH32V303 (CB, RB) have one advanced-control
  timer, TIM1, and three general-purpose ones, TIM2..TIM4; the
  CH32V203RB adds TIM5, which chapter 15's own opening note makes
  thirty-two bits on the CH32V20x_D8 class; and the 256 KB CH32V303 (RC,
  VC) carry the whole chapter set - four advanced-control timers (TIM1,
  TIM8, TIM9, TIM10), four general-purpose ones (TIM2..TIM5, TIM5
  sixteen bits there, measured) and the two basic timers of chapter 16,
  TIM6 and TIM7, which no CH32V203 has. The driver folds those facts
  out of the part table's masks and no file but `parts/` names a part.
- **A basic timer is a time base and nothing else** (16.2.2): no
  channel, no slave controller, no external trigger, no down-counting,
  no burst engine - CTLR1, CTLR2's MMS, UIE/UDE, UIF, UG, CNT, PSC and
  ATRLR are its whole register file (16.4). Its TRGO goes to the DAC
  and, on this family, to TIM9's ITR2 and ITR3 (table 14-2), which is
  how it is measured with no pad at all.
- **An advanced or a general-purpose timer has the whole of version 1**: the
  slave controller, the encoder modes, the external trigger, the DMA burst. Only
  the break unit, the repetition counter and the three complementary outputs are
  the advanced ones' alone. `TimerV1Features` in the header is the row.
- **The manuals disagree on the encoder's modes 1 and 2**: this one's 14.4.3 gives
  mode 1 the edges of TI2, while the driver's names give it TI1's, and no CH32 has
  been measured ([../st/timer_v1.md](../st/timer_v1.md), "On a CH32"). Mode 3
  counts both.
- **The dual-edge capture register TIMx_AUX is the CH32V30x_D8's - and
  a lot's.** 14.3.11 and 15.3.9 give channels 2..4 of every advanced
  and general-purpose timer a mode that captures both edges of an input
  and holds the pulse width in one register (CCyS = 11 with CAP_ED_CHy
  set), "only available for lot numbers where the penultimate sixth bit
  is not zero" - a rule no register states and the part number does not
  carry. On the CH32V303VCT6 of the bench TIMx_AUX keeps no bit written
  into it, on TIM1 and TIM2 alike, read over the debug port and from the
  program: this die's lot has no such register.
  `Tim<n>::dual_edge_capture()` writes its bit, reads it back, and answers false
  with nothing else written where the bit did not stay.
- **The counters count HCLK**, at every rate this stratum makes. The rule is
  "the bus clock when that bus's prescaler is 1, twice it otherwise" (3.3.1), and
  the only divided bus is PB1, at two ([clock.md](clock.md)).
  `clock_hz_now(hclk)` reads the same number back out of RCC as a witness.

## The pads

- **A pad is a remap column, not a per-pin selector.** AFIO_PCFR1 and
  PCFR2 hold one field per timer and its value selects a whole column
  of tables 10-15 to 10-22, so an advanced timer's nine signals move
  together and a general-purpose timer's five do ([pin.md](pin.md) for
  the mechanism). The driver takes both the code and the pads from
  [afio.hpp](../../brio/ch32vx03/afio.hpp), so a remap and a pad cannot
  disagree, and a column whose pads this package does not bond is
  refused there. TIM8's two columns, TIM9's four and TIM10's four are
  the CH32V303RC's and VC's; TIM3's external trigger is PD2 in every
  column, TIM4's is PE0 in both of its own (the V3.5 datasheet's table
  3-4 - a pad only the LQFP100 bonds), and TIM5 has no column at all:
  its channels are PA0..PA3 and its one field moves channel 4 to the
  LSI.
- **An output wants the alternate function, an input a plain input**: the
  timer's input is the pad's own buffer (10.2.4). `TimPad::claim()` and
  `claim_input(pull)` write the one and the other.

## The triggers, the vectors and the DMA requests

- **Which timer each ITRx is, is per instance** (tables 14-2 and 15-2):
  TIM1 listens to TIM5/2/3/4, TIM8 to TIM1/2/4/5, TIM9 to TIM10/5/6/7 -
  the one timer the two basic timers' TRGO reaches - TIM10 to
  TIM9/2/4/5, TIM2 to TIM1/8/3/4, TIM3 to TIM1/2/5/4, TIM4 to TIM1/2/3/8
  and TIM5 to TIM2/3/4/8. The driver folds the table through the
  presence of the master and answers zero for a link a part has not got:
  TIM5 and TIM8 on most CH32V203, TIM8 on the CH32V203RB and the two 128
  KB CH32V303. `tim_trigger_index_for(slave, master)` reads it the way a
  caller thinks: name the master, get the index. Every link into TIM5,
  TIM8, TIM9 and TIM10, and every link TIM8 and TIM5 master, is measured
  on the CH32V303VCT6.
- **TIM2's ITR1 is "TIM8/USB/ETH" in table 15-2, and AFIO's
  TIM2ITR1_RM is the one field that could move it.** On the CH32V20x_D6
  the field is read-only at zero, measured ([pin.md](pin.md)), so the
  table's TIM8 - which that class has not got - is the only connection
  there is. On the CH32V303VCT6 the field takes a write, and TIM2's ITR1
  counts TIM8's TRGO at either value of it, measured; what else its
  second value connects is not.
- **An advanced timer has four vectors and none of them is shared.**
  Table 9-2 gives TIM1 the break, update, trigger/commutation and
  capture/compare lines at 40..43 on every class, and the CH32V30x_D8's
  own table gives TIM8 59..62, TIM9 90..93 and TIM10 94..97 - entries
  the CH32V203's classes give to other peripherals or do not have. The
  general-purpose timers have one line each (44..46; TIM5 at 65 on the
  CH32V203RB and 66 on the CH32V303) and the basic timers one each (70
  and 71). `vector_flags(irq)` is what a
  handler passes the ISR body so that one line cannot consume another's
  event; measured on TIM1 on both parts and on TIM8, TIM9 and TIM10.
- **Each timer's requests are a controller's fixed channels**, the
  channel being the request on this family ([dma.md](dma.md) drives
  the DMA1 ones, and the burst engine's registers). The CH32V303's own
  timers raise theirs on DMA2 (tables 11-3 and 11-4): TIM5's CH4 and
  TRIG on channel 1, CH3 and UP on 2, CH2 on 4, CH1 on 5; TIM6's UP on
  3 and TIM7's on 4; TIM8's CH3 and UP on 1, CH4, TRIG and COM on 2, CH1
  on 3, CH2 on 5; TIM9's UP on 6, CH1 on 7, CH4 on 8, CH2 on 9, TRIG and
  COM on 10, CH3 on 11; TIM10's CH4 on 6, TRIG and COM on 7, CH1 on 8,
  CH3 on 9, CH2 on 10, UP on 11. The CH32V203RB's TIM5 raises its own on
  that part's single controller (table 11-6). They are rows of the
  request table ([dma_engine.hpp](../../brio/ch32vx03/dma_engine.hpp)),
  the enables (`*_dma`) are this driver's verbs and the channel is the
  DMA chapter's, which measures TIM5's, TIM6's and TIM7's updates on
  DMA2 ([dma.md](dma.md)).

## How to use it

A frequency measured with nothing attached - one timer clocking another over an
internal trigger:

```cpp
constexpr uint8_t itr = brio::tim_trigger_index_for(2, 3);   // TIM3 reaches TIM2 on ITR2
brio::Tim<2>::init();
brio::Tim<3>::init();
(void)brio::TimEventCounter<brio::Tim<2>>::setup(brio::tim_itr(itr));
(void)brio::Tim<3>::configure({.prescaler = 143, .period = 99});   // 10 kHz
(void)brio::Tim<3>::master(brio::TimMasterMode::update);     // the master, started after
brio::Tim<3>::enable(true);
```

A capture handed to a meter latch, which is where a reading crosses out of the
interrupt:

```cpp
using Edge = brio::TimIntervalMeter<brio::Tim<3>, 1>;
using Latch = brio::MeterLatch<uint32_t, P, 0>;

BRIO_CH32_VECTOR(tim3_handler) {
    if ((brio::Tim<3>::isr() & Edge::capture_flag) != 0u) {
        if (const auto d = Edge::interval()) { Latch::store(*d); }
    }
}
```

An advanced timer's four vectors, each answering for its own flags, and a break
vector that masks itself while its input stands:

```cpp
BRIO_CH32_VECTOR(tim1_cc_handler) {
    const uint32_t hit = brio::Tim<1>::isr(
        brio::Tim<1>::vector_flags(brio::Irq::tim1_cc));
    // ... hit carries the capture/compare flags alone
}

BRIO_CH32_VECTOR(tim8_brk_handler) {
    using T = brio::Tim<8>;
    if ((T::isr(T::vector_flags(brio::Irq::tim8_brk)) & T::break_flag) != 0u) {
        T::interrupts(T::break_interrupt, false);   // until BKIN has returned
    }
}
```

## Bench findings

Taken with the family's own driver, which the version's has replaced, at 144 MHz
on the CH32V203C8T6, the CH32V303CBT6 and the CH32V303VCT6. The first two had
nothing wired, the third two jumpers, PA6 to PA1 and PC6 to PB8. The numbers are
the CH32V203C8T6's and the CH32V303CBT6's where one number is given, and named
where they differ.

**A forced level waits for a running counter.** On TIM2 (the CH32V203C8T6) and
TIM3 (the CH32V303VCT6), a channel forced active on a running counter drives its
pad high; the counter stopped, the pad stays high, and forced inactive it still
stays high until the counter runs again; a `configure()` with its update, the
counter stopped, moves nothing either. A counter that never ran holds its
outputs low, forced active or not. The serial peer's waveform engine rests on it
([usart.md](usart.md), "This part as the desk's instrument").

**The one pulse returns the line by itself**: OPM with PWM mode 1, a 144-count
pulse low from the compare to the reload - the pad 144 to 160 cycles low on an
8-cycle sampler on both parts, CEN cleared by the update and the pad high again
with the counter stopped at zero.

**The time base against the core's counter.** A 1 MHz counter advanced
34464 counts in 100 ms where 100000 modulo its sixteen bits is 34464 -
exact; a 1 kHz update arrived fifty times in 50 ms (forty-nine in one
run of ten on the CH32V203C8T6); twenty periods of
200, 1000 and 5000 us measured 4000, 20000 and 100000 us on the STK,
each exact to its printed microsecond.

**Both shadow registers, caught in the act.** At 1 MHz with a period
of 1999, the auto-reload shortened to 999 at a count near 200 and the
counter read 1300 us later: with ARPE set the register reads back 999
at once and the counter stands at 1500 to 1501 - the old period still
running, the new one in force only at the update - and without ARPE the
same write takes at once and the counter stands at 500 to 501, having
wrapped at the new period, which is what shows the reading tells the
two apart. A prescaler written while running moved the counter 776
counts (780 to 784 on the CH32V303CBT6, 774 on the CH32V303VCT6) in the
next five microseconds and 5 in the five after a software update - the
old rate, then the new one.

**A timer capturing its own output.** Channel 1 making a 1000 us PWM and
channel 2 reading the SAME input through the indirect mapping captured
high times of **100, 250, 500 and 750 us** for compares of 100, 250, 500
and 750 - to the microsecond, four for four. The same arrangement is
what found the preload trap: before a software update was added to the
setup, those four readings came back one case late.

**A second timer measuring the first, over the PA6-PA1 jumper**
(CH32V303VCT6): TIM2 read TIM3's wave as a period of **999 us** and a
high time of **299 us** for 1000 and 300 asked.

**The repetition counter: one update in RPTCR + 1 periods** (TIM1 on every part and TIM8 on the CH32V303VCT6). Edge-aligned at a
100 us period with RPTCR 0, 1, 4 and 255, and centre-aligned with
ATRLR 100 (100 us between an overflow and the next underflow) at 0, 1
and 3: every interval between update flags within **46 cycles** of
(RPTCR + 1) x the counts over ten runs on the CH32V203C8T6 and **37**
on the CH32V303CBT6, against a bound of 500 (each stamp up to one poll
turn and one tick handler late) - 3686400 cycles at 255 read as 3686364
to 3686424. Centre-aligned, the overflow and the
underflow each count: at RPTCR 0 the updates alternate direction, at 1
and 3 every update lands at an UNDERFLOW (the counter reads up after
each), with the counter started from zero by configure()'s update.

**Centre-aligned counting, and when the compare flag rises** (TIM3 at 1 MHz, ATRLR 500, a compare of 200). Mode 1 raised CC1IF only
counting down, mode 2 only counting up - seven rises of seven, 999 to
1000 us apart - and mode 3 on both, the gaps alternating **600 and 400
us** (599 to 600, 399 to 400), each the one its starting direction says,
ten runs a part. The wave is the same in all three: on the
CH32V303VCT6, over the PA6-PA1 jumper, TIM2 read a period of **999 us**
and a high time of **399 us**
(1000 and 400 asked: PWM1 high for twice the compare around each
underflow, in twice ATRLR) in every mode, and TIM8 centre-aligned with
ATRLR 1000 and a compare of 300, over the PC6-PB8 jumper, a period of
**2000** counts and a high time of **600** (CH32V303VCT6).

**The dead band, measured as the gap it is.** TIM1 at half duty with DTG
0xFF and CKD at four: the gap between channel 1 falling and its
complement rising measures **27555 to 27854 ns over ten runs against
the 28000 ns** the code asks for (27506 to 28013 on the CH32V303CBT6),
each end of it found by a poll whose turn - a pad read and a read of
the kernel's cycle count - is some forty cycles, 0.3 us at 144 MHz; the
two outputs are high for **471 us each** of a 1000 us period, and of 20000 samples of the two pads
**none** caught them both high. The DTG ladder reads back through all
four of its ranges (32, 158, 376 and 1008 tDTS ticks for 0x20, 0x8F,
0xCF and 0xFF). TIM8's pair on PC6 and PA7 (CH32V303VCT6), each read on
its own pad: the same ladder, a gap of **27812 ns** for the same 28000,
and none of 20000 samples both high, polled with a pad read a turn.

**The meters.** Six rising edges 1000 us apart, made by the CPU through a
channel's output stage, read as intervals of **1001 us** (1000 to 1001
on the CH32V303CBT6), with four
readings overwritten in the latch before the loop took one - and a
second `take()` with no new capture answers nothing, which is
design/meters.md's discard-stale rule. PWM input mode over the TI1 XOR,
with the CPU making a 300-of-1000 us wave, measured **1001 to 1002 us
of period and 300 to 301 us of high time** on both the CH32V203C8T6 and
the CH32V303CBT6, and **1000 and 301** on the CH32V303VCT6.

**Two timers, no pad.** Twenty milliseconds of a 10 kHz update on TRGO
counted **201** on the slave in external clock mode 1; twenty periods of
a 25 % duty gated the slave for **5000 us** of the 20000 - exactly the
high time. In reset mode the slave's counter sat at **0** after 5 ms of
triggers 200 us apart; in trigger mode it was idle before the master and
had counted **3000 us** after 3 ms of it, CEN set by hardware; gated on
the master's enable signal it counted **2000 us** while the master ran
and **0** after it stopped.

**The tasks.** A 500 us periodic tick arrived 100 times in 50 ms. A one
pulse asked for 200 us of delay and 500 us of width rose **200 us** after
its trigger and lasted **500 to 501 us** on the pad, and the counter stopped
itself at the update that ended it. The encoder, its two tracks written
by the PORT, counted **40** for ten quadrature cycles forward and
**-40** for ten back, with CTLR1.DIR following.

**The break.** The software break cleared MOE and raised BIF; with AOE
set it cleared MOE and the outputs were back three periods later; and
the BKIN pad driven high by the port itself broke the outputs - which is
the same finding as the capture's, the alternate-function input being
the pad's own buffer.

**A compare request keeps up with edges 14 core cycles apart and not 12.**
Sixty-four toggles a list, the next compare value streamed by DMA1 at very_high into CHxCVR on each match (CCyDE, no preload), the
counter at 144 MHz with no prescaler and the core polling the channel's
flag: at 14 cycles apart and above every list completed on time, on
both channels and both parts; at 12 and below a toggle was missed and
the list completed a counter wrap late. A list whose edges come closer
than that is not one this path can play.

**The vectors.** Two milliseconds of a 100 us TIM1 delivered **20 update
and 20 compare** calls on two different lines, the trigger vector ran
once and the break vector once, and each body's mask carried only the
flags its vector answers for (0x2 and 0x80). TIM3's single line ran 20
times for ten periods of two events each. A flag whose interrupt is not
enabled stands after `isr()`.

**A plain output pad reaches a capture input, and a forced output does
not reach a pad in encoder mode.** Sixteen edges written on PA6 in
output mode: **16 captures**. The same channel's forced output mode
drives its pad while SMS is zero and leaves it where it rests while SMS
names an encoder mode - high on both WeAct boards, where PB6 carries
the bench pair's I2C pull-up, and on the CH32V303VCT6's board, whose
PB6 carries an external pull-up of its own.

**The CH32V303VCT6's own timers.**

- **TIM8 captured by TIM4 over the PC6-PB8 jumper**: at 1 kHz with high
  times of 100, 250, 500, 750 and 900 counts of 1000, then 125 of 500
  (2 kHz), 50 of 200 (5 kHz), 3600 of 14400 (10 kHz on the undivided
  clock) and 720 of 1440 (100 kHz), TIM4 read every period and every
  high time to the count, nine for nine.
- **TIM8's four vectors**: 20 update and 20 compare calls on two lines
  in 2 ms of a 100 us period; the trigger/commutation line ran once for
  a trigger and once for a commutation, its last mask 0x20; the break
  line ran once for a software break (mask 0x80) and once for a 2 us
  pulse on BKIN (PA6) driven by the port, MOE set before the pulse and
  cleared by it, BIF standing in the body and cleared once the pad had
  fallen.
- **TIM9 and TIM10 with no wire**: each kept the core's time (50
  updates of a 1 kHz period in 50 ms), each channel 3's PWM with a
  compare of 300 left through its pad (PA4 and PC3) and came back on
  channel 4 through the indirect mapping as **300 us**, and each ran 20
  update and 20 compare calls on its own two lines in 2 ms of a 100 us
  period.
- **TIM5's width**: 0x12345 written into the auto-reload read 0x2345,
  0x1FFF0 into the counter read 0xFFF0 and 0x54321 into CH1CVR read
  0x4321; run from 0xFFF0 for 10 us the counter read 0x5E0 - sixteen
  bits, as the driver states for this class.
- **The basic timers**: TIM6 and TIM7 each made twenty update periods
  of 100 us in **2000 us** on the core's counter, ran their own vector
  50 times in 5 ms, and their TRGO reached TIM9's ITR2 and ITR3 - **201**
  updates counted in 20 ms, every one - with a channel's TRGO code
  refused on both.
- **The class's internal triggers**: every link into TIM8 (from TIM1,
  TIM2, TIM4, TIM5), into TIM9 (TIM10, TIM5, TIM6, TIM7) and into TIM10
  (TIM9, TIM2, TIM4, TIM5), TIM8 mastering TIM4 and TIM5, and TIM5
  mastering TIM1, TIM3 and being mastered by TIM2, TIM3 and TIM4 -
  nineteen links, each counting **201** of the master's two hundred
  updates; and TIM2's ITR1 counted TIM8's **201** with TIM2ITR1_RM at
  0 and **201** with it at 1.
- **TIM3's external trigger on PD2**, the pad driven by the port:
  forty pulses counted **40** on rising edges, **40** inverted, **20**
  prescaled by two and **5** by eight in external clock mode 2, and
  **40** through external clock mode 1 on ETRF.
- **The dual-edge capture**: TIM2's TIMx_AUX read 0x0 after CAP_ED_CH2
  was written, CHCTLR1 0x0 before and after - the verb answered false
  and wrote nothing else.

## Not covered yet

Driver gaps, each with its reason:

- **A task that owns a DMA channel.** The requests, the burst and the addresses a
  controller is pointed at are the driver's, and [dma.md](dma.md) drives them on
  the silicon. Which channel to spend is the program's choice on a family where
  the channel is the request.
- **A break vector's policy for a break that stands.** `isr()` clears BIF and
  returns, which on an input held at its active level is a livelock (measured);
  masking the break interrupt until the input returns, or clearing BKE, is the
  program's choice, and no verb here makes it.

Implemented but not bench-verified:

- **Everything, in this form**: no CH32 has run the version's driver. The figures
  above are the family's earlier one's.
- **Which input the encoder's modes 1 and 2 count**
  ([../st/timer_v1.md](../st/timer_v1.md), "On a CH32"): mode 3 alone was run.
- **The dual-edge capture on a die that has it.** The verb writes
  CAP_ED_CHy, reads it back and configures the channel only when the
  bit stayed; on the CH32V303VCT6 it did not. A CH32V303 from a lot whose penultimate sixth digit is not zero, measuring a
  pulse on TIM2's channel 2 over the PA6-PA1 jumper against the
  two-channel method, would measure it - and say which width the
  register holds.
- **The 32-bit TIM5 of the CH32V203RB.** It exists on that part alone,
  which no board here carries; the family fixture instantiates every
  verb of it, and the CH32V303's sixteen-bit TIM5 measures the same
  block at the other width.
- **The channels' input filters and prescalers**, and **the external trigger on a
  CH32V203**: TIM3's is PD2, which the LQFP48 does not bond, and TIM1's is PA12,
  which the USB owns on that board. The version's suite judges all of them, on
  TIM2 and TIM3.
- **A signal from outside the chip**: every waveform above was made by a channel,
  by the port or by another timer. What an encoder or a motor's Hall sensors do
  to these tasks needs a wire and a source.
- **The commutation of a three-phase bridge**: six outputs switched together on a
  Hall transition need a driver stage and a motor.
- **The pads of the CH32V303's extra advanced timers beyond their default
  columns**: table data judged by the bonding, and most of them reach nothing on
  a board here.
- **The parts other than the CH32V203C8, the CH32V303CB and the
  CH32V303VC.** Which timers a part has, their width and their pads fold
  through its own table, and the whole stratum compiles for all thirteen
  both ways the hardware prologue can be built (`brio check ch32vx03`):
  the CH32V303RC's four advanced timers on the LQFP64's pads are
  asserted at compile time and measured on no board. What would measure
  them is a board.
