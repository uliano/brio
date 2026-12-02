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
// THE PADS, free on both WeAct boards and on a header pin each:
//   PA0, PB0   line 0 through two ports (the multiplexer; PA0 is also
//              TIM2_CH1, AF1, letter w's timer output)
//   PA4        line 4
//   PB5        line 5
// Avoided: PA9/PA10 (the console), PA13/PA14 (SWD), PB2 (the LED), PC13
// (the key: its toggling disturbs the LSE, ES0565 2.2.1), PC14/PC15 and
// PH0/PH1 (the crystals), PC8..PC12 and PD2 (the microSD socket).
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
//   e  the multiplexer: one line, two ports, the pad that goes quiet
//   f  one vector per line: lines 4 and 5 each served by their own
//   l  THE LATENCY: from the cycle before the store that raises a pad to
//      the handler's stamp, its third instruction (two literal loads
//      precede it), twenty edges, beside the core's
//      exception entry
//   w  a CPU EVENT: EMR set and IMR clear, a timer's one pulse on PA0
//      ends a WFE with no interrupt and no pending bit
//
// build: boards = h562rg,h562vg
// build: monitor_speed = 115200

#include <stdint.h>

#include "board.hpp"
#include "stm32h5/clock.hpp"
#include "stm32h5/delay.hpp"
#include "stm32h5/dwt.hpp"
#include "stm32h5/exti.hpp"
#include "stm32h5/nvic.hpp"
#include "stm32h5/pin.hpp"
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
using PadA4 = Pin<'A', 4>;
using PadB5 = Pin<'B', 5>;
using LineA0 = ExtInt<PadA0>;
using LineB0 = ExtInt<PadB0>;
using Line4 = ExtInt<PadA4>;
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
    bench.verdict("IMR2 came out of reset at 18.7.29's 0x07DBBFFF less the lines this part has not got",
                  boot_imr2 == (0x07DBBFFFu & exti_implemented_mask2));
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
    PadA4::input(PinPull::up);
    settle();
    const bool up = PadA4::read();
    PadA4::input(PinPull::down);
    settle();
    const bool down = !PadA4::read();
    bench.verdict("PA4 follows its own pull up and down (the pad is free)", up && down);

    reset_counts();
    PadA4::output(false);
    (void)Line4::select();
    (void)Line4::configure(ExtiSense::both);
    (void)Line4::clear();
    (void)Line4::arm(true);
    Nvic::enable(Line4::irq());
    for (int i = 0; i < 4; ++i) {
        PadA4::set();
        settle();
        PadA4::clear();
        settle();
    }
    const uint32_t r = rise4, f = fall4;
    print(serial, "  PA4 driven as an output: ", r, " rising and ", f, " falling edges seen", crlf);
    bench.verdict("the line sees a pad its owner drives (4 up, 4 down)", r == 4u && f == 4u);

    PadA4::analog();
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
    PadA4::output(false);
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
        PadA4::set();
        settle();
        const bool r = Line4::rising_pending();
        const bool f_after_rise = Line4::falling_pending();
        PadA4::clear();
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
    (void)LineA0::select();
    LineA0::release();
    PadB0::release();
}

// =============================================================================
// f - one vector per line
// =============================================================================
void tf_vectors() {
    PadA4::output(false);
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
    PadA4::set();
    settle();
    const uint32_t r4a = rise4, r5a = rise5;
    PadB5::set();
    settle();
    PadB5::clear();
    settle();
    PadB5::set();
    settle();
    const uint32_t r4b = rise4, r5b = rise5;
    bench.verdict("PA4's edge enters EXTI4's handler only", r4a == 1u && r5a == 0u);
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
    PadA4::output(false, {.speed = PinSpeed::very_high});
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
    for (int i = 0; i < 20; ++i) {
        const uint32_t before = rise4;
        const uint32_t t0 = brio::CycleCounter::now();
        PadA4::set();
        // A run of single-cycle instructions for the edge to land in, so
        // the instruction the exception interrupts is always a NOP from
        // the warm cache and the figure is the entry's alone.
        __asm volatile(".rept 64\n\tnop\n\t.endr" ::: "memory");
        (void)wait_until<Ruler>([&] { return rise4 != before; }, 10);   // 10 us: the entry is well under 1 us
        const uint32_t d = stamp4 - t0;
        samples[i] = d;
        if (rise4 != before) {
            ++seen;
            lo = d < lo ? d : lo;
            hi = d > hi ? d : hi;
        }
        PadA4::clear();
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
    // nothing should vary once the handler is in the cache (warmed by a
    // software trigger first: a cold handler enters up to 8 cycles later);
    // 4 cycles of margin.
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
    const brio::ExtiPending p = brio::Exti::isr(Line5::mask);
    rise5 = rise5 + (p.rising != 0u ? 1u : 0u);
    fall5 = fall5 + (p.falling != 0u ? 1u : 0u);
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
        } else if (!bench.handle(static_cast<char>(c))) {
            brio::print(serial, "unknown letter (? for the menu)", brio::crlf);
        }
        bench.prompt();
    }
}
