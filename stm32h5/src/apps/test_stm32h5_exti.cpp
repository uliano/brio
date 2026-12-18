// test_stm32h5_exti - the reference bench suite for the STM32H5's
// EXTENDED INTERRUPT AND EVENT CONTROLLER (RM0481 ch. 18): the pin senses
// stm32h5/pin.hpp deliberately does not have, from the multiplexer to the
// sixteen vectors, the latency from a pad's edge to the handler, and the
// CPU event that ends a WFE.
//
// A test_<target>_<subject> suite is a menu of single-letter tests over
// the console, judged by brio's "ALL: N pass, M fail" grammar
// (util/testbench.hpp owns that grammar). It is a REFERENCE test: it is
// meant to keep passing through every later restructuring of the code
// under it.
//
// NOTHING TO WIRE. The EXTI watches a GPIO port's input, which stays live
// in input, output and alternate modes, so a pad can be walked between
// the rails by its own pull or driven by its own output driver, and the
// line sees a real edge on a real pin; letter b measures both before
// anything after it is believed, and the one mode that hides a pad
// (analog). Letter w drives a pad from a timer's output instead, the one
// way to make an edge while the core sleeps.
//
// THE PADS, free on the three WeAct boards - no net of the board and no
// wire of the pair (docs/stm32h5/README.md: PA2..PA8, PB6, PB7) - each on a
// header pin, on every package:
//   PA0, PB0   line 0 through two ports (the multiplexer; PA0 is also
//              TIM2_CH1, AF1, letter w's timer output); PE0 the third port
//              on the LQFP100. On the STM32H523 board PA0 carries the key,
//              to ground through 330 Ohm: the key is not pressed during a
//              run
//   PC4        line 4 (PB4 on the STM32H523's LQFP48, which bonds no PC4)
//   PB5        line 5
// Avoided: PA2..PA8, PB6 and PB7 (the pair's wires: the far board's pads
// sit on them), PA9/PA10 (the console), PA13/PA14 (SWD), PB2 (the LED),
// PC13 (the key: its toggling disturbs the LSE, ES0565 2.2.1), PC14/PC15
// and PH0/PH1 (the crystals), PC8..PC12 and PD2 (the microSD socket). No
// letter drives a pad the far board reaches, so the far board may run any
// image. PB13 and PB14 can come out of a reset with a Type-C dead-battery
// pull-down on them, which the pin verbs release before they configure
// either (stm32h5/pin.hpp, fact 6); letter t judges that.
//
// What is exercised, letter by letter:
//   a  the block: the header's geometry, the reset masks this boot found,
//      the sixteen vectors, every refusal (a direct line's triggers and
//      event bit, a line the part has not got, a port it does not have)
//   b  the stimulus, measured: a pad follows its own pull, the line sees a
//      pad its owner is DRIVING, analog mode blinds it
//   c  the four senses counted on self-driven edges; the two pending
//      registers proven to be two
//   d  the software trigger through the real vector, and the pending bit
//      that only an unmasked interrupt leaves (18.4.1)
//   e  the multiplexer: one line, two ports (three on the LQFP100, port E
//      with them), the pad that goes quiet
//   f  one vector per line: lines 4 and 5 each served by their own
//   l  THE LATENCY: from the cycle before the store that raises a pad to
//      the handler's stamp, its third instruction (two literal loads
//      precede it), twenty edges, beside the core's
//      exception entry
//   w  a CPU EVENT: EMR set and IMR clear, a timer's one pulse on PA0
//      ends a WFE with no interrupt and no pending bit
//   p  EVERY FREE PAD (the list above tp_pads(): every bonded pad with no
//      job on the board and no wire of the pair - 24 on the LQFP64, 55 on
//      the LQFP100, 17 on the LQFP48): its pull up and down read back, open drain floating to
//      its pull and sinking low, both driven levels read back, and its EXTI
//      line moved to its port seeing both edges
//   k  AN EDGE POSTED INTO A RUNNING KERNEL: EXTI5's handler posts each of
//      PB5's driven edges to an active object, one at a time and in a burst
//      of six that waits in its queue, every one dispatched in order
//   t  THE TYPE-C DEAD-BATTERY PULL-DOWN released by the pin verbs: every
//      configuring verb on PB13 or PB14 - and none on another pad - sets
//      PWR_UCPDR.UCPD_DBDIS, and a pad whose pull-down stands once the
//      behaviour is given back reads high again once a verb configures it;
//      once the bit stands, a configuring verb does not write PWR_UCPDR (a
//      DWT comparator watches it)
//
// build: boards = h562rg,h562vg,h523ce
// build: monitor_speed = 115200

#include <stdint.h>

#include <type_traits>

#include "board.hpp"
#include "kernel/event_queue.hpp"
#include "kernel/fsm.hpp"
#include "kernel/post.hpp"
#include "kernel/tenuto.hpp"
#include "stm32h5/clock.hpp"
#include "stm32h5/delay.hpp"
#include "stm32h5/dwt.hpp"
#include "stm32h5/exti.hpp"
#include "stm32h5/nvic.hpp"
#include "stm32h5/pin.hpp"
#include "stm32h5/platform.hpp"
#include "stm32h5/ticker.hpp"
#include "stm32h5/tim.hpp"
#include "stm32h5/usart.hpp"
#include "util/print.hpp"
#include "util/test_wait.hpp"
#include "util/testbench.hpp"

using SysClock = board::Clock;
constexpr SysClock clock;

namespace {

using namespace brio;

constexpr UartPins console_pins{.tx = board::console_tx, .rx = board::console_rx};
using Serial = Uart<board::console_usart, console_pins>;
constexpr Serial serial;

TestBench<Serial> bench;

struct Ruler {
    static uint32_t now() { return CycleCounter::now(); }
    static constexpr uint32_t hz() { return SysClock::hz; }
};
static_assert(CycleRuler<Ruler>);

using PadA0 = Pin<'A', 0>;
using PadB0 = Pin<'B', 0>;
/// Line 4's pad: PC4, or PB4 on the STM32H523's LQFP48, which bonds no PC4.
using PadC4 = std::conditional_t<board::is("h523ce"), Pin<'B', 4>, Pin<'C', 4>>;
using PadB5 = Pin<'B', 5>;
using LineA0 = ExtInt<PadA0>;
using LineB0 = ExtInt<PadB0>;
using Line4 = ExtInt<PadC4>;
using Line5 = ExtInt<PadB5>;
static_assert(exti_lines_distinct<LineA0, Line4, Line5>());

// The boot's masks, read before anything touches them.
uint32_t boot_imr1 = 0, boot_imr2 = 0, boot_emr1 = 0;

// Per-line counts and the latency stamp, written by the handlers.
volatile uint32_t rise0 = 0, fall0 = 0, rise4 = 0, fall4 = 0, rise5 = 0, fall5 = 0;
volatile uint32_t stamp4 = 0;

void reset_counts() {
    rise0 = 0;
    fall0 = 0;
    rise4 = 0;
    fall4 = 0;
    rise5 = 0;
    fall5 = 0;
}

/// Settle: a few microseconds for a pull to move a pad, or an edge to
/// reach a handler (the handler's entry is measured in letter l: well
/// under a microsecond).
void settle() { (void)delay_us(clock, 20); }   // 20 us is far below the cap: never refused

void console_drain() { (void)brio::console_drain<Ruler, Serial>(); }

// =============================================================================
// a - the block
// =============================================================================
void ta_block() {
    print(serial, "  IMR1 at boot ", hex(boot_imr1), ", IMR2 ", hex(boot_imr2), ", EMR1 ", hex(boot_emr1), crlf);
    bench.verdict("sixteen GPIO lines (EXTICR: four registers of four fields)", Exti::gpio_lines == 16u);
    bench.verdict("IMR1 came out of reset at 0xFFFE0000 (18.7.27: every direct line unmasked)",
                  boot_imr1 == 0xFFFE0000u);
    // 18.7.29 prints 0x07DBBFFF for the H56x/H573; its bit 26 is line 58,
    // which table 157's footnotes give to the H523/H533 and H543/H553 only,
    // and which the H562's header leaves out of EXTI_IMR2_IM_Msk.
    // 18.7.29 prints no value for the H523: its register is judged on the
    // lines the part has, the others being reserved (bit 14, line 46, reads
    // 1 there).
    if constexpr (expected_dev_id == 0x484u) {
        bench.verdict("IMR2 came out of reset at 18.7.29's 0x07DBBFFF less the lines this part has not got",
                      boot_imr2 == (0x07DBBFFFu & exti_implemented_mask2));
    } else {
        bench.verdict("IMR2 came out of reset at 18.7.29's 0x07DBBFFF on the lines this part has",
                      (boot_imr2 & exti_implemented_mask2) == (0x07DBBFFFu & exti_implemented_mask2));
    }
    bench.verdict("line 49 (LPTIM2_CH1) came out of reset unmasked: ES0565 2.2.32's subject",
                  (boot_imr2 & (1u << (49u - 32u))) != 0u);
    bench.verdict("EMR1 came out of reset at 0", boot_emr1 == 0u);
    bool vectors = true;
    for (uint8_t l = 0; l < 16u; ++l) {
        vectors = vectors && Exti::irq(l) == static_cast<IRQn_Type>(EXTI0_IRQn + l) &&
                  Exti::vector_lines(Exti::irq(l)) == (1u << l);
    }
    bench.verdict("one vector per line, EXTI0_IRQn .. EXTI15_IRQn, each answering its own line", vectors);
    bench.verdict("line 17 (RTC) is direct: no trigger to set", !Exti::sense(17, ExtiSense::rising));
    bench.verdict("line 38 (LPTIM1) is direct: no software trigger, no event bit",
                  !Exti::trigger(38) && !Exti::event(38, true));
    bench.verdict("line 70 does not exist on this part", !Exti::implemented(70) && !Exti::interrupt(70, true));
    bench.verdict("no port J to select", !Exti::select(3, 'J'));
    bench.verdict("line 16 (PVD) is configurable", Exti::configurable(16));
}

// =============================================================================
// b - the stimulus
// =============================================================================
void tb_stimulus() {
    PadC4::input(PinPull::up);
    settle();
    const bool up = PadC4::read();
    PadC4::input(PinPull::down);
    settle();
    const bool down = !PadC4::read();
    if constexpr (board::is("h523ce")) {
        bench.verdict("PB4 follows its own pull up and down (the pad is free)", up && down);
    } else {
        bench.verdict("PC4 follows its own pull up and down (the pad is free)", up && down);
    }

    reset_counts();
    PadC4::output(false);
    (void)Line4::select();
    (void)Line4::configure(ExtiSense::both);
    (void)Line4::clear();
    (void)Line4::arm(true);
    Nvic::enable(Line4::irq());
    for (int i = 0; i < 4; ++i) {
        PadC4::set();
        settle();
        PadC4::clear();
        settle();
    }
    const uint32_t r = rise4, f = fall4;
    if constexpr (board::is("h523ce")) {
        print(serial, "  PB4 driven as an output: ", r, " rising and ", f, " falling edges seen", crlf);
    } else {
        print(serial, "  PC4 driven as an output: ", r, " rising and ", f, " falling edges seen", crlf);
    }
    bench.verdict("the line sees a pad its owner drives (4 up, 4 down)", r == 4u && f == 4u);

    PadC4::analog();
    reset_counts();
    // In analog mode the input buffer is off: the line holds its last
    // level and no edge reaches it whatever the pad does (nothing drives
    // it now, the pad floats).
    for (int i = 0; i < 4; ++i) {
        settle();
    }
    bench.verdict("analog mode: nothing reaches the line", rise4 == 0u && fall4 == 0u);
    Nvic::disable(Line4::irq());
    Line4::release();
}

// =============================================================================
// c - the senses and the two pending registers
// =============================================================================
void tc_senses() {
    PadC4::output(false);
    (void)Line4::select();
    Nvic::disable(Line4::irq());   // polled: the pending bits themselves are read
    (void)Line4::arm(true);        // 18.4.1: no pending bit without an unmasked interrupt
    struct Case {
        ExtiSense s;
        bool rise;
        bool fall;
        const char* name;
    };
    const Case cases[] = {
        {ExtiSense::none, false, false, "none: neither edge pends"},
        {ExtiSense::rising, true, false, "rising: only RPR pends"},
        {ExtiSense::falling, false, true, "falling: only FPR pends"},
        {ExtiSense::both, true, true, "both: one bit in each register"},
    };
    for (const Case& k : cases) {
        (void)Line4::configure(k.s);
        (void)Line4::clear();
        PadC4::set();
        settle();
        const bool r = Line4::rising_pending();
        const bool f_after_rise = Line4::falling_pending();
        PadC4::clear();
        settle();
        const bool f = Line4::falling_pending();
        bench.verdict(k.name, r == k.rise && !f_after_rise && f == k.fall);
        (void)Line4::clear();
    }
    bench.verdict("the sense reads back as written", Line4::sense() == ExtiSense::both);
    (void)Line4::clear();
    bench.verdict("clear() leaves nothing pending", !Line4::pending());
    Line4::release();
}

// =============================================================================
// d - the software trigger and the masked pending bit
// =============================================================================
void td_software() {
    PadB5::input(PinPull::down);
    (void)Line5::select();
    (void)Line5::configure(ExtiSense::none);   // 18.7.3: independent of RTSR and FTSR
    (void)Line5::clear();
    reset_counts();
    (void)Line5::arm(true);
    Nvic::enable(Line5::irq());
    for (int i = 0; i < 3; ++i) {
        (void)Line5::trigger();
        settle();
    }
    bench.verdict("three software triggers, three rising entries into EXTI5's handler, no falling",
                  rise5 == 3u && fall5 == 0u);
    bench.verdict("SWIER reads 0 after the trigger (18.7.3)", (Exti::regs().SWIER1 & Line5::mask) == 0u);
    Nvic::disable(Line5::irq());
    (void)Line5::arm(false);
    (void)Line5::trigger();
    settle();
    const bool masked_pending = Line5::pending();
    (void)Line5::arm(true);
    const bool after_unmask = Line5::pending();
    print(serial, "  with IMR clear a trigger leaves pending=", masked_pending ? "yes" : "no",
          ", and unmasking after it shows pending=", after_unmask ? "yes" : "no", crlf);
    bench.verdict("an edge on a masked line leaves no pending bit (18.4.1, table 158)", !masked_pending && !after_unmask);
    (void)Line5::clear();
    Line5::release();
}

// =============================================================================
// e - the multiplexer
// =============================================================================
/// Line 0 moved to pad 0 of port L - port E, which only the LQFP100 bonds -
/// with PA0 and PB0 driven high beside it (a template, so that a package
/// without the pad compiles the leg out).
template <char L>
void mux_leg_on() {
    if constexpr ((package_port_pads(L) & 1u) != 0u) {
        using PadE0 = Pin<L, 0>;
        using LineE0 = ExtInt<PadE0>;
        PadE0::output(false);
        (void)LineA0::clear();
        (void)LineE0::select();
        const bool sel_e = Exti::selected(0) == L;
        PadA0::set();
        PadB0::set();
        settle();
        const bool ab_seen_while_e = LineE0::pending();
        PadE0::set();
        settle();
        const bool e_seen = LineE0::pending();
        bench.verdict("line 0 moved to port E (EXTICR reads 'E'): PE0 pends it, PA0 and PB0 do not",
                      sel_e && e_seen && !ab_seen_while_e);
        PadE0::clear();
        PadA0::clear();
        PadB0::clear();
        (void)LineE0::clear();
        PadE0::release();
    } else {
        bench.skip("line 0 on port E: this package bonds no port E (the LQFP100 does)");
    }
}

void te_mux() {
    PadA0::output(false);
    PadB0::output(false);
    Nvic::disable(LineA0::irq());
    (void)LineA0::select();
    (void)LineA0::configure(ExtiSense::rising);
    (void)LineA0::arm(true);
    (void)LineA0::clear();
    PadB0::set();
    settle();
    const bool b_seen_while_a = LineA0::pending();
    PadA0::set();
    settle();
    const bool a_seen = LineA0::pending();
    PadA0::clear();
    PadB0::clear();
    settle();
    (void)LineA0::clear();
    (void)LineB0::select();
    const bool sel_b = Exti::selected(0) == 'B';
    PadA0::set();
    settle();
    const bool a_seen_while_b = LineA0::pending();
    PadB0::set();
    settle();
    const bool b_seen = LineB0::pending();
    bench.verdict("line 0 on port A: PA0 pends it, PB0 does not", a_seen && !b_seen_while_a);
    bench.verdict("line 0 moved to port B (EXTICR reads 'B'): PB0 pends it, PA0 does not",
                  sel_b && b_seen && !a_seen_while_b);
    PadA0::clear();
    PadB0::clear();
    settle();
    mux_leg_on<'E'>();
    (void)LineA0::select();
    LineA0::release();
    PadB0::release();
}

// =============================================================================
// f - one vector per line
// =============================================================================
void tf_vectors() {
    PadC4::output(false);
    PadB5::output(false);
    (void)Line4::select();
    (void)Line5::select();
    (void)Line4::configure(ExtiSense::rising);
    (void)Line5::configure(ExtiSense::rising);
    (void)Line4::clear();
    (void)Line5::clear();
    reset_counts();
    (void)Line4::arm(true);
    (void)Line5::arm(true);
    Nvic::enable(Line4::irq());
    Nvic::enable(Line5::irq());
    PadC4::set();
    settle();
    const uint32_t r4a = rise4, r5a = rise5;
    PadB5::set();
    settle();
    PadB5::clear();
    settle();
    PadB5::set();
    settle();
    const uint32_t r4b = rise4, r5b = rise5;
    if constexpr (board::is("h523ce")) {
        bench.verdict("PB4's edge enters EXTI4's handler only", r4a == 1u && r5a == 0u);
    } else {
        bench.verdict("PC4's edge enters EXTI4's handler only", r4a == 1u && r5a == 0u);
    }
    bench.verdict("PB5's two edges enter EXTI5's handler only", r4b == 1u && r5b == 2u);
    Nvic::disable(Line4::irq());
    Nvic::disable(Line5::irq());
    Line4::release();
    Line5::release();
}

// =============================================================================
// l - the latency
// =============================================================================
void tl_latency() {
    console_drain();
    PadC4::output(false, {.speed = PinSpeed::very_high});
    (void)Line4::select();
    (void)Line4::configure(ExtiSense::rising);
    (void)Line4::clear();
    reset_counts();
    (void)Line4::arm(true);
    Nvic::enable(Line4::irq());
    (void)Line4::trigger();   // the handler's path into the instruction cache
    (void)delay_us(clock, 20);
    uint32_t lo = 0xFFFFFFFFu, hi = 0, seen = 0;
    uint32_t samples[20] = {};
    // Pass 0 is a warm-up edge through this same loop, not timed: the
    // software trigger above brought the handler into the instruction
    // cache, and this pass brings the loop's own code - the store, the
    // run of NOPs, the wait - so the NOP the first timed edge interrupts
    // is a cache hit like every later one's. Without it the first edge
    // entered 4 to 7 cycles later on some runs (31 and 34 against 27,
    // measured on both boards).
    for (int i = 0; i <= 20; ++i) {
        const uint32_t before = rise4;
        const uint32_t t0 = brio::CycleCounter::now();
        PadC4::set();
        // A run of single-cycle instructions for the edge to land in, so
        // the instruction the exception interrupts is always a NOP from
        // the warm cache and the figure is the entry's alone.
        __asm volatile(".rept 64\n\tnop\n\t.endr" ::: "memory");
        (void)wait_until<Ruler>([&] { return rise4 != before; }, 10);   // 10 us: the entry is well under 1 us
        const uint32_t d = stamp4 - t0;
        if (i > 0) {
            samples[i - 1] = d;
            if (rise4 != before) {
                ++seen;
                lo = d < lo ? d : lo;
                hi = d > hi ? d : hi;
            }
        }
        PadC4::clear();
        settle();
    }
    Nvic::disable(Line4::irq());
    Line4::release();
    print(serial, "  samples:");
    for (uint32_t v : samples) {
        print(serial, " ", v);
    }
    print(serial, crlf);
    print(serial, "  pad edge to handler: ", lo, "..", hi, " cycles at 250 MHz (", seen, " of 20 edges)", crlf);
    // The bound: the core's exception entry (PM0264 2.4.7.1: eight words
    // stacked while the vector is fetched - ARM quotes 12 cycles for the
    // M33, a number none of the documents of record prints), the store's
    // trip to AHB2, the GPIO input sampled every AHB clock (13.3.8), the
    // EXTI's clocked stage and the NVIC: 40 cycles is the entry three times
    // over and still 160 ns. The spread: the edge is generated by the core's
    // own store and every stage after it runs on HCLK, and the instruction
    // the exception interrupts is a NOP from the warm cache every time, so
    // nothing should vary once the handler and the loop are in the cache
    // (the handler warmed by a software trigger, the loop by its untimed
    // pass 0: either cold enters up to 8 cycles later); 4 cycles of
    // margin.
    bench.verdict("every edge reached the handler", seen == 20u);
    bench.verdict("the latency is a few tens of cycles (<= 40) and steady (spread <= 4)",
                  hi <= 40u && hi - lo <= 4u);
}

// =============================================================================
// w - a CPU event ends a WFE
// =============================================================================
void tw_event() {
    console_drain();
    using T = Tim<2>;
    constexpr PinSel tim2_ch1{'A', 0, PinFunction::af1};
    T::init();
    TimPad<tim2_ch1>::claim();
    // A pulse 25000 counts (100 us at 250 MHz) after fire(), 2500 wide.
    const bool shot = TimOnePulse<T, 0>::setup(0, 25'000, 2'500);
    (void)LineA0::select();
    (void)LineA0::configure(ExtiSense::rising);
    (void)LineA0::arm(false);
    (void)LineA0::event(true);
    (void)LineA0::clear();
    uint32_t slept = 0;
    {
        // Masked: with PRIMASK set no exception is taken and none wakes the
        // WFE, so the timer's edge, through EMR, is the only way out.
        InterruptGuard guard;
        __SEV();
        __WFE();   // consume the event register's own latch
        const uint32_t t0 = brio::CycleCounter::now();
        TimOnePulse<T, 0>::fire();
        __WFE();
        slept = brio::CycleCounter::now() - t0;
    }
    const bool pending = LineA0::pending();
    (void)LineA0::event(false);
    LineA0::release();
    T::release();
    TimPad<tim2_ch1>::release();
    print(serial, "  WFE slept ", slept, " cycles for an edge 25000 timer counts away", crlf);
    bench.verdict("the timer's one pulse armed", shot);
    // The edge is 25000 counts after the counter starts, the counter starts
    // within a few cycles of fire() (CEN set, 43.6.1: one cycle later), and
    // the wake from WFE takes a few more; 25000..25200 brackets both.
    bench.verdict("the WFE ended at the pad's edge, not before and not much after (25000..25200 cycles)",
                  slept >= 25'000u && slept <= 25'200u);
    bench.verdict("an event leaves no pending bit (table 158: EMR alone latches nothing)", !pending);
}

// =============================================================================
// p - every free pad: its pulls, open drain, both driven levels, its line
// =============================================================================
// THE FREE PADS: every pad the build's package bonds but those with a job on
// the board or a wire of the pair - PA2..PA8, PB6 and PB7 (the pair's
// wires, docs/stm32h5/README.md: a pad of the other board, or a pull-up
// stm32h5_pair.hpp states, sits on each), PA9/PA10 (the console), PA13/PA14 (SWD), PB2 (the
// LED, 5.1 kOhm and 10 kOhm to ground), PC8..PC12 and PD2 (the microSD
// socket), PC13 (the key; ES0565 2.2.1), PC14/PC15 and PH0/PH1 (the
// crystals). PA11/PA12 (the USB-C connector) are driven but their pulls
// not judged: a host on the cable pulls them. The LQFP64 leaves 24 pads,
// the LQFP100 55 (ports D and E on it too). On the STM32H523 board PB2 is
// free (its LED is on PC13, its key on PA0 with no pull of the board's)
// and the LQFP48 bonds no PB9, PB11 or PC0..PC12: 17 pads.
constexpr uint16_t bit16(uint8_t n) { return static_cast<uint16_t>(1u << n); }
constexpr uint16_t drive_a = bit16(0) | bit16(1) | bit16(11) | bit16(12) | bit16(15);
constexpr uint16_t pull_a = bit16(0) | bit16(1) | bit16(15);
constexpr uint16_t free_b = board::is("h523ce") ? static_cast<uint16_t>(0xFFFFu & ~(bit16(6) | bit16(7)))
                                                : static_cast<uint16_t>(0xFFFFu & ~(bit16(2) | bit16(6) | bit16(7)));
constexpr uint16_t free_c = 0x00FFu;
constexpr uint16_t free_d = static_cast<uint16_t>(0xFFFFu & ~bit16(2));
constexpr uint16_t free_e = 0xFFFFu;

struct PadTally {
    uint16_t pads = 0;
    uint16_t pull_pads = 0;
    uint16_t pull_bad = 0;
    uint16_t od_bad = 0;
    uint16_t level_bad = 0;
    uint16_t line_bad = 0;
};

/// One port's free pads, one at a time: the pull up and down read back,
/// open drain (the level a floating pad's pull gives it, and the low it
/// sinks), push-pull both levels read back, and the pad's EXTI line moved
/// to this port seeing both driven edges (its NVIC line closed: the pending
/// bits are read, 18.4.1 - IMR set). Each pad given back to analog, the
/// line to port A. Prints the pads that failed.
template <char L>
void sweep_port(uint16_t drive, uint16_t pull, PadTally& t) {
    using Pt = Port<L>;
    const uint16_t pads = static_cast<uint16_t>(drive & Pt::bonded);
    for (uint8_t n = 0; n < 16u; ++n) {
        const uint32_t m = 1u << n;
        if ((pads & m) == 0u) {
            continue;
        }
        ++t.pads;
        bool pull_ok = true, od_ok = true;
        if ((pull & m) != 0u) {
            ++t.pull_pads;
            Pt::configure_mask(m, PinMode::input, {.pull = PinPull::up});
            settle();
            const bool up = (Pt::in() & m) != 0u;
            Pt::configure_mask(m, PinMode::input, {.pull = PinPull::down});
            settle();
            const bool down = (Pt::in() & m) == 0u;
            pull_ok = up && down;
            Pt::out_set(m);
            Pt::configure_mask(m, PinMode::output, {.pull = PinPull::down, .open_drain = true});
            settle();
            const bool float_low = (Pt::in() & m) == 0u;
            Pt::configure_mask(m, PinMode::output, {.pull = PinPull::up, .open_drain = true});
            settle();
            const bool float_high = (Pt::in() & m) != 0u;
            Pt::out_clear(m);
            settle();
            const bool sinks = (Pt::in() & m) == 0u;
            od_ok = float_low && float_high && sinks;
        }
        Pt::out_clear(m);
        Pt::configure_mask(m, PinMode::output, {});
        Nvic::disable(Exti::irq(n));
        (void)Exti::select(n, L);
        (void)Exti::sense(n, ExtiSense::both);
        (void)Exti::interrupt(n, true);
        settle();
        (void)Exti::clear(n);
        Pt::out_set(m);
        settle();
        const bool high = (Pt::in() & m) != 0u;
        const bool rose = Exti::rising_pending(n) && !Exti::falling_pending(n);
        (void)Exti::clear(n);
        Pt::out_clear(m);
        settle();
        const bool low = (Pt::in() & m) == 0u;
        const bool fell = Exti::falling_pending(n) && !Exti::rising_pending(n);
        (void)Exti::release(n);
        // The line pended with IMR set and its NVIC line closed: release()
        // clears the EXTI's bits, the NVIC keeps the vector pending - a
        // handler entry with no edge for the next letter that opens it.
        Nvic::clear_pending(Exti::irq(n));
        (void)Exti::select(n, 'A');
        Pt::configure_mask(m, PinMode::analog, {});
        const bool level_ok = high && low;
        const bool line_ok = rose && fell;
        t.pull_bad += pull_ok ? 0u : 1u;
        t.od_bad += od_ok ? 0u : 1u;
        t.level_bad += level_ok ? 0u : 1u;
        t.line_bad += line_ok ? 0u : 1u;
        if (!(pull_ok && od_ok && level_ok && line_ok)) {
            print(serial, "  P", L, n, ": pulls ", pull_ok ? "ok" : "BAD", ", open drain ", od_ok ? "ok" : "BAD",
                  ", levels ", level_ok ? "ok" : "BAD", ", line ", line_ok ? "ok" : "BAD", crlf);
        }
    }
}

void tp_pads() {
    // PB13 and PB14 can come out of a reset with the Type-C dead-battery
    // pull-down (RM0481 10.11.10), stronger than the pad's own pulls: the
    // mask form that configures them below releases it first
    // (stm32h5/pin.hpp, fact 6), so their pulls are judged as any other.
    PadTally t;
    sweep_port<'A'>(drive_a, pull_a, t);
    sweep_port<'B'>(free_b, free_b, t);
    sweep_port<'C'>(free_c, free_c, t);
    if constexpr (port_exists('D')) {
        sweep_port<'D'>(free_d, free_d, t);
    }
    if constexpr (port_exists('E')) {
        sweep_port<'E'>(free_e, free_e, t);
    }
    // The count is the package's: 24 free pads on the LQFP64, 55 on the
    // LQFP100 (the list above against DS14258 figures 5 and 8), 17 on the
    // LQFP48 (DS14540 figure 5).
    constexpr uint16_t expected = package == Package::lqfp100 ? 55u : package == Package::lqfp48 ? 17u : 24u;
    print(serial, "  ", t.pads, " free pads (", t.pull_pads, " with their pulls judged)", crlf);
    bench.equals("free pads swept (the package's count)", t.pads, expected);
    bench.equals("pads that did not follow their own pull up and down", t.pull_bad, 0u);
    bench.equals("pads whose open drain did not float to the pull and sink low", t.od_bad, 0u);
    bench.equals("pads whose input did not read both driven levels", t.level_bad, 0u);
    bench.equals("pads whose EXTI line, moved to the pad's port, missed a driven edge", t.line_bad, 0u);
}

// =============================================================================
// k - an edge posted into a running kernel
// =============================================================================
using P = Stm32h5Platform<>;

struct Edge {
    uint8_t rising;
    uint32_t stamp;   ///< the handler's cycle count
};

/// The active object the edges are posted to: it counts them, checks that
/// they alternate, and stamps each dispatch.
struct Catcher : Fsm<Catcher, Edge> {
    static inline EventQueue<Event, 8, P> queue;
    static inline uint32_t seen = 0;
    static inline uint32_t out_of_order = 0;
    static inline uint8_t expect_rising = 1;
    static inline uint32_t worst_cycles = 0;
    static void clear() {
        seen = 0;
        out_of_order = 0;
        expect_rising = 1;
        worst_cycles = 0;
    }
    static void init() { start(&only); }
    static Status only(const Event& e);
};

using K = Tenuto<P, Catcher>;
volatile bool kernel_on = false;
volatile uint32_t posted = 0, refused = 0;

Catcher::Status Catcher::only(const Event& e) {
    return match(e,
        [](Entry) { return handled(); },
        [](Edge g) {
            const uint32_t d = brio::CycleCounter::now() - g.stamp;
            worst_cycles = d > worst_cycles ? d : worst_cycles;
            out_of_order += g.rising == expect_rising ? 0u : 1u;
            expect_rising = g.rising != 0u ? 0u : 1u;
            ++seen;
            return handled();
        },
        [](auto) { return unhandled(); });
}

/// Run the kernel's steps until `n` edges have been dispatched, at most
/// 10 ms.
bool pump_until(uint32_t n) {
    const bool ok = wait_until<Ruler>(
        [n] {
            (void)K::step();
            return Catcher::seen >= n;
        },
        10'000u);
    while (K::step()) {
    }
    return ok;
}

void tk_kernel() {
    console_drain();
    K::init_all();
    Catcher::clear();
    posted = 0;
    refused = 0;
    PadB5::output(false);
    (void)Line5::select();
    (void)Line5::configure(ExtiSense::both);
    (void)Line5::clear();
    (void)Line5::arm(true);
    kernel_on = true;
    Nvic::clear_pending(Line5::irq());   // whatever an earlier letter left pending on the vector
    Nvic::enable(Line5::irq());
    // One edge at a time: each posted by EXTI5's handler, dispatched by
    // the next steps of the loop.
    bool each = true;
    for (uint32_t i = 0; i < 8u; ++i) {
        PadB5::set();
        each = each && pump_until(2u * i + 1u);
        PadB5::clear();
        each = each && pump_until(2u * i + 2u);
    }
    const uint32_t one_worst = Catcher::worst_cycles;
    // A burst: six edges before the loop runs a step - six events waiting
    // in the queue (eight deep), dispatched in order after it.
    const uint32_t before = Catcher::seen;
    for (int i = 0; i < 3; ++i) {
        PadB5::set();
        settle();
        PadB5::clear();
        settle();
    }
    const bool queued = Catcher::seen == before;
    const bool burst = pump_until(before + 6u);
    kernel_on = false;
    Nvic::disable(Line5::irq());
    Line5::release();
    print(serial, "  ", Catcher::seen, " edges dispatched (", posted, " posted, ", refused, " refused), ",
          Catcher::out_of_order, " out of order; one at a time the handler's stamp to the dispatch took at most ",
          one_worst, " cycles", crlf);
    bench.verdict("sixteen edges one at a time: each posted by the handler and dispatched by the loop", each);
    bench.verdict("a burst of six: queued while no step ran, then dispatched whole", queued && burst);
    bench.verdict("every edge in order (rising and falling alternating), none refused by the queue",
                  Catcher::out_of_order == 0u && refused == 0u && posted == Catcher::seen && Catcher::seen == 22u);
}

// =============================================================================
// t - the Type-C dead-battery pull-down, released by the pin verbs
// =============================================================================
// stm32h5/pin.hpp's fact 6: after a reset the dead-battery behaviour
// may hold PB13 (UCPD1_CC1) and PB14 (UCPD1_CC2) down until
// PWR_UCPDR.UCPD_DBDIS is set (RM0481 10.11.10), and every verb that
// configures one of the two sets it first. Three questions:
//
// 1. WHICH VERBS RELEASE. The bit is read-write and a system reset clears
//    it, so the letter clears it - the reset state, the behaviour given
//    back - runs ONE verb, and reads it: set after every configuring verb
//    on PB13 or PB14, still clear after a verb on PB12 (a free pad of the
//    same port) and after the mask form naming neither.
// 2. THE PADS. Each CC pad under its own pull-up, the behaviour given back
//    with the pad left configured: where a pull-down stands the pad falls
//    LOW (staged), and the verb that configures it again must bring it
//    back HIGH. The bounds: with the pull-down gone the pad sits at least
//    at VDD - 200 nA x 50 kOhm = 3.29 V against VIH = 0.7 x 3.3 = 2.31 V
//    (DS14540 table 56: RPU 30..50 kOhm, an FT pad's leakage 200 nA, and
//    nothing else on these pads on the bench boards); with one standing,
//    VDD x Rd / (Rd + RPU) is under VIL = 0.3 x VDD for any Rd up to 0.3 x
//    30 / 0.7 = 12.9 kOhm. How long the behaviour takes to switch the
//    pull-down in is not documented, so the fall is waited for with a
//    budget of 1000 us - a thousand time constants of the pull-up against
//    the pad's 5 pF and the board's (50 kOhm x 20 pF = 1 us) - and its
//    time printed. A pad that stays high has nothing standing to release
//    on this chip, and the letter says why: CC1's behaviour is stopped by
//    the option bit USBPD_DIS where it reads 1 (RM0481 7.11.23, read and
//    printed here), and CC2's is armed by UCPD1_DB2 on PC9 (DS14258 table
//    14, DS14540 table 13), which the LQFP48 does not bond. The level
//    verdict is judged only over the pads that staged; where none did it
//    is a SKIP, since a pad that never fell cannot tell a release.
// 3. THE SECOND VERB WRITES NOTHING. The release reads first: with
//    UCPD_DBDIS set it writes nothing (stm32h5/pin.hpp). Reading the
//    register before and after a verb cannot show that - a
//    read-modify-write that finds the bit set writes back the very value
//    it read - so the letter watches the WRITES: a DWT comparator on the
//    word of PWR_UCPDR, raising its MATCHED bit on a write to that word and
//    on nothing else. Two controls make the watch believable on this chip:
//    a plain read of the register must not raise it, and the first verb
//    after the behaviour is given back - which must write the register -
//    must. Then each second verb on PB13 or PB14 must not raise it, and
//    the bit still stands.
volatile uint32_t& ucpdr() { return PWR->UCPDR; }
bool dbdis() { return (ucpdr() & PWR_UCPDR_UCPD_DBDIS) != 0u; }
void give_back() { ucpdr() = ucpdr() & ~PWR_UCPDR_UCPD_DBDIS; }

/// The bit cleared, `verb` run, the bit asked: true when the verb set it.
template <class Verb>
bool sets_dbdis(Verb verb) {
    give_back();
    verb();
    return dbdis();
}

/// A DWT comparator that watches one word for WRITES (ARMv8-M; the fields
/// are RM0481 66.6.1's DWT_FUNCTR1, the MATCH codes the architecture
/// manual's): DWT_COMP1 the word's address, DWT_FUNCTION1 with MATCH
/// 0b0101, a data address matched on writes only, DATAVSIZE 0b10, the
/// four bytes of the word, and ACTION 0b00, "trigger only" - which sets
/// the comparator's MATCHED bit and raises no debug event, so a probe left
/// attached halts nothing. MATCHED clears when FUNCTION1 is read.
/// Comparator 1 is one that matches data addresses (its ID field,
/// 0b11010); the DWT needs DEMCR.TRCENA, which main()'s
/// CycleCounter::init() sets. This letter is its only user.
struct WriteWatch {
    static constexpr uint32_t data_address_write = 0b0101u;
    static constexpr uint32_t word = 0b10u << DWT_FUNCTION_DATAVSIZE_Pos;
    static void arm(const volatile uint32_t* w) {
        DWT->FUNCTION1 = 0u;
        DWT->COMP1 = static_cast<uint32_t>(reinterpret_cast<uintptr_t>(w));
        DWT->FUNCTION1 = word | data_address_write;
        (void)hit();
    }
    /// Whether a write landed on the word since the last call.
    static bool hit() { return (DWT->FUNCTION1 & DWT_FUNCTION_MATCHED_Msk) != 0u; }
    static void disarm() { DWT->FUNCTION1 = 0u; }
};

/// One second verb run under the watch: true when it wrote the word.
template <class Verb>
bool writes_ucpdr(Verb verb) {
    (void)WriteWatch::hit();
    verb();
    return WriteWatch::hit();
}

struct CcReading {
    bool staged = false;          ///< fell low once the behaviour was given back
    uint32_t fall_cycles = 0;     ///< how long the fall took
    bool high_after = false;      ///< high again once the verb configured the pad
};

template <class Pad>
CcReading stage(uint32_t& high_before) {
    CcReading r{};
    Pad::input(PinPull::up);
    settle();
    high_before += Pad::read() ? 1u : 0u;
    give_back();
    const auto fall = cycles_until<Ruler>([] { return !Pad::read(); }, 1'000u);
    r.staged = fall.has_value();
    r.fall_cycles = fall.value_or(0u);
    Pad::input(PinPull::up);
    settle();
    r.high_after = Pad::read();
    Pad::analog();
    return r;
}

void tt_dead_battery() {
    using Cc1 = Pin<'B', 13>;
    using Cc2 = Pin<'B', 14>;
    using Other = Pin<'B', 12>;

    // 2 first: the pads.
    uint32_t high_before = 0;
    const CcReading r1 = stage<Cc1>(high_before);
    const CcReading r2 = stage<Cc2>(high_before);
    const auto show = [](const char* name, const CcReading& r) {
        if (r.staged) {
            print(serial, "  ", name, ": STAGED, fell low in ", r.fall_cycles / (SysClock::hz / 1'000'000u), " us",
                  crlf);
        } else {
            print(serial, "  ", name, ": not staged (stayed high)", crlf);
        }
    };
    show("PB13 (CC1)", r1);
    show("PB14 (CC2)", r2);
    // RM0481 7.11.23: OPTSR2's bit 8, USBPD_DIS, 1 = CC1's dead-battery
    // behaviour disabled. Read, not assumed.
    const bool usbpd_dis = (FLASH->OPTSR2_CUR & FLASH_OPTSR2_USBPD_DIS) != 0u;
    print(serial, "  FLASH_OPTSR2_CUR ", hex(FLASH->OPTSR2_CUR), ": USBPD_DIS ", usbpd_dis ? 1 : 0, crlf);
    if (!r1.staged) {
        print(serial, "  CC1 not staged: ",
              usbpd_dis ? "USBPD_DIS reads 1, which stops its behaviour"
                        : "USBPD_DIS reads 0 - its arming pad PA9 (UCPD1_DB1) was not high",
              crlf);
    }
    if (!r2.staged) {
        print(serial, "  CC2 not staged: ",
              pad_bonded('C', 9) ? "its arming pad PC9 (UCPD1_DB2) is not held high on this board"
                                 : "its arming pad PC9 (UCPD1_DB2) is not bonded in this package",
              crlf);
    }
    print(serial, "  CC pads high under their own pull-up once configured: ", high_before, " of 2", crlf);
    const uint8_t staged = static_cast<uint8_t>((r1.staged ? 1u : 0u) + (r2.staged ? 1u : 0u));
    const uint8_t back_high = static_cast<uint8_t>((r1.staged && r1.high_after ? 1u : 0u) +
                                                  (r2.staged && r2.high_after ? 1u : 0u));
    if (staged == 0u) {
        bench.skip("neither CC pad staged on this chip (the reasons above): the levels cannot tell a release");
    } else {
        bench.equals("staged CC pads that read high again once a verb configured them (3.29 V against VIH "
                     "2.31 V released; one that stays low is a verb that did not release)",
                     back_high, staged);
    }

    // 1: the bit, verb by verb.
    uint8_t missed = 0;
    missed += sets_dbdis([] { Cc1::output(); }) ? 0u : 1u;
    missed += sets_dbdis([] { Cc1::output(false); }) ? 0u : 1u;
    missed += sets_dbdis([] { Cc1::input(PinPull::none); }) ? 0u : 1u;
    missed += sets_dbdis([] { Cc1::analog(); }) ? 0u : 1u;
    missed += sets_dbdis([] { Cc1::function(PinFunction::af0); }) ? 0u : 1u;
    missed += sets_dbdis([] { Cc1::release(); }) ? 0u : 1u;
    missed += sets_dbdis([] { Cc1::pull(PinPull::none); }) ? 0u : 1u;
    missed += sets_dbdis([] { Port<'B'>::configure_mask(Cc1::mask, PinMode::analog, {}); }) ? 0u : 1u;
    missed += sets_dbdis([] { PinSet<Cc1>::configure(PinMode::analog); }) ? 0u : 1u;
    missed += sets_dbdis([] { Cc2::analog(); }) ? 0u : 1u;
    missed += sets_dbdis([] { Port<'B'>::configure_mask(Cc2::mask | Other::mask, PinMode::analog, {}); })
                  ? 0u
                  : 1u;
    uint8_t stray = 0;
    stray += sets_dbdis([] { Other::input(PinPull::none); }) ? 1u : 0u;
    stray += sets_dbdis([] { Other::pull(PinPull::none); }) ? 1u : 0u;
    stray += sets_dbdis([] { Other::analog(); }) ? 1u : 0u;
    stray += sets_dbdis([] { Port<'B'>::configure_mask(Other::mask, PinMode::analog, {}); }) ? 1u : 0u;
    print(serial, "  verbs on PB13/PB14 that left UCPD_DBDIS clear: ", missed,
          "; verbs on PB12 that set it: ", stray, crlf);
    bench.equals("verbs on a CC pad that did not set UCPD_DBDIS (output, output(level), input, analog, "
                 "function, release, pull, the mask form, PinSet on PB13; analog on PB14; the mask form "
                 "naming PB14 and PB12)",
                 missed, uint8_t{0});
    bench.equals("verbs on PB12, and the mask form naming it alone, that set UCPD_DBDIS", stray, uint8_t{0});

    // 3: the second verb writes nothing.
    give_back();   // the next verb must write
    WriteWatch::arm(&ucpdr());
    const uint32_t plain_read = ucpdr();
    (void)plain_read;
    const bool read_seen = WriteWatch::hit();
    Cc1::input(PinPull::none);
    const bool first_seen = WriteWatch::hit();
    const bool first_set = dbdis();
    uint8_t wrote = 0;
    wrote += writes_ucpdr([] { Cc1::input(PinPull::up); }) ? 1u : 0u;
    wrote += writes_ucpdr([] { Cc1::output(); }) ? 1u : 0u;
    wrote += writes_ucpdr([] { Cc1::output(false); }) ? 1u : 0u;
    wrote += writes_ucpdr([] { Cc1::function(PinFunction::af0); }) ? 1u : 0u;
    wrote += writes_ucpdr([] { Cc1::pull(PinPull::none); }) ? 1u : 0u;
    wrote += writes_ucpdr([] { Cc1::release(); }) ? 1u : 0u;
    wrote += writes_ucpdr([] { Port<'B'>::configure_mask(Cc1::mask, PinMode::analog, {}); }) ? 1u : 0u;
    wrote += writes_ucpdr([] { PinSet<Cc1>::configure(PinMode::analog); }) ? 1u : 0u;
    wrote += writes_ucpdr([] { Cc2::input(PinPull::up); }) ? 1u : 0u;
    wrote += writes_ucpdr([] { Cc2::analog(); }) ? 1u : 0u;
    constexpr uint8_t second_verbs = 10;
    const bool still_set = dbdis();
    WriteWatch::disarm();
    print(serial, "  a plain read of PWR_UCPDR seen as a write: ", read_seen ? "YES" : "no",
          "; the first verb after the give-back wrote it: ", first_seen ? "yes" : "NO",
          "; second verbs that wrote it: ", wrote, " of ", second_verbs, crlf);
    bench.verdict("the watch's controls: a plain read of PWR_UCPDR not seen, the first verb after the give-back "
                  "seen writing it and leaving UCPD_DBDIS set",
                  !read_seen && first_seen && first_set);
    bench.equals("second verbs on PB13 or PB14 (input, output, output(level), function, pull, release, the mask "
                 "form, PinSet; input and analog on PB14) that wrote PWR_UCPDR",
                 wrote, uint8_t{0});
    bench.verdict("and UCPD_DBDIS stands after them", still_set);

    const bool released = ucpd_dead_battery_release();   // left set, as a release leaves it
    bench.verdict("and the explicit verb sets it and reads it back", released && dbdis());
}

void banner() {
    print(serial, crlf, "test_stm32h5_exti - the STM32H5's EXTI: senses, pending registers, the multiplexer, "
          "sixteen vectors, the latency, the CPU event", crlf);
    bench.menu();
}

} // namespace

// ---- target glue ------------------------------------------------------------
extern "C" void EXTI0_IRQHandler() {
    const brio::ExtiPending p = brio::Exti::isr(LineA0::mask);
    rise0 = rise0 + (p.rising != 0u ? 1u : 0u);
    fall0 = fall0 + (p.falling != 0u ? 1u : 0u);
}
extern "C" void EXTI4_IRQHandler() {
    stamp4 = brio::CycleCounter::now();
    const brio::ExtiPending p = brio::Exti::isr(Line4::mask);
    rise4 = rise4 + (p.rising != 0u ? 1u : 0u);
    fall4 = fall4 + (p.falling != 0u ? 1u : 0u);
}
extern "C" void EXTI5_IRQHandler() {
    const uint32_t stamp = brio::CycleCounter::now();
    const brio::ExtiPending p = brio::Exti::isr(Line5::mask);
    rise5 = rise5 + (p.rising != 0u ? 1u : 0u);
    fall5 = fall5 + (p.falling != 0u ? 1u : 0u);
    if (kernel_on && (p.rising != 0u || p.falling != 0u)) {
        const uint8_t rising = p.rising != 0u ? 1u : 0u;
        if (brio::post<Catcher>(Edge{rising, stamp})) {
            posted = posted + 1u;
        } else {
            refused = refused + 1u;
        }
    }
}
extern "C" void USART1_IRQHandler() { (void)Serial::isr(); }
extern "C" void SysTick_Handler() { brio::Ticker::tick(); }

int main() {
    boot_imr1 = brio::Exti::regs().IMR1;
    boot_imr2 = brio::Exti::regs().IMR2;
    boot_emr1 = brio::Exti::regs().EMR1;
    const bool clock_ok = SysClock::init();
    (void)brio::CycleCounter::init();
    const bool serial_ok = Serial::init(clock, 115200);
    const bool tick_ok = brio::Ticker::init(clock);
    brio::enable_interrupts();

    bench.letter('a', "the block: geometry, reset masks, vectors, refusals", ta_block);
    bench.letter('b', "the stimulus: pull, drive, analog", tb_stimulus);
    bench.letter('c', "the four senses and the two pending registers", tc_senses);
    bench.letter('d', "the software trigger and the masked pending bit", td_software);
    bench.letter('e', "the multiplexer: one line, two ports", te_mux);
    bench.letter('f', "one vector per line", tf_vectors);
    bench.letter('l', "the latency from a pad's edge to the handler", tl_latency);
    bench.letter('w', "a CPU event ends a WFE", tw_event);
    bench.letter('p', "every free pad: pulls, open drain, both levels, its line through the multiplexer", tp_pads);
    bench.letter('k', "an edge posted into a running kernel", tk_kernel);
    bench.letter('t', "the Type-C dead-battery pull-down, released by the pin verbs", tt_dead_battery);

    if (serial_ok) {
        brio::print(serial, brio::crlf, "boot: clk=", clock_ok ? "PLL1" : "FAILED", " tick=",
                    tick_ok ? "SysTick" : "FAILED", brio::crlf);
        banner();
        bench.prompt();
    }

    for (;;) {
        uint8_t c = 0;
        if (!Serial::read_byte(c)) {
            continue;
        }
        if (c == '\r' || c == '\n') {
            continue;
        }
        brio::print(serial, static_cast<char>(c), brio::crlf);
        if (c == '?') {
            banner();
        } else {
            bench.handle(static_cast<char>(c));   // a key it does not hold answered by the bench
        }
        bench.prompt();
    }
}
