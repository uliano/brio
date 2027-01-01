// test_ch32_tim - the bench suite of what the CH32V00x's timers have and the
// general timer has not (ch32v00x/tim.hpp): TIM3 (RM ch. 13), WCH's bits of
// CTLR1, and the chip's table as the silicon shows it - the gates, the
// addresses, the vectors and the two internal triggers. What TIM1 and TIM2
// share with every timer of the version is the version's suite's
// (test/st/timer_v1_suite.hpp), which wants more timers than these parts
// have. NO WIRE.
//
// A test_<target>_<subject> suite is a menu of single-letter tests over
// the console, judged by brio's "ALL: N pass, M fail" grammar
// (util/testbench.hpp). The LED is the board's (board.hpp), never claimed
// here.
//
// What is exercised, letter by letter:
//   a  the blocks: the reset values of the three, what a part has not as
//      refusals (a repetition on TIM2, a pair dead time on TIM1, TIM3's
//      DMA request off channel 1), and CTLR1's top bits, which configure()
//      keeps
//   d  THE TABLE'S LINKS AND LINES: TIM2 counting TIM1's update on ITR0,
//      TIM1 counting TIM2's on ITR1, each master's update counted by its
//      own vector over the same window
//   e  TIM3: clocked by TIM1's trigger (external clock mode 1), its
//      count against TIM1's updates; its channel 3 match as a DMA
//      request (table 8-2: DMA channel 1) - which serves ONCE
//   x  (outside z) what re-arms TIM3's request, probed nine ways: only
//      the RCC reset pulse does; the same request on TIM2 paces a
//      channel every period, into its own compare register or a sink
//
// Letters e and x, and the TIM3 clauses of letter a, build where the part
// has the block (the CH32V006).
//
// build: boards = v006k8,v006f8,v003f4
// build: monitor_speed = 115200

#include <stdint.h>

#include "ch32v00x/clock.hpp"
#include "ch32v00x/delay.hpp"
#include "ch32v00x/dma.hpp"
#include "ch32v00x/pfic.hpp"
#include "ch32v00x/pin.hpp"
#include "ch32v00x/platform.hpp"
#include "ch32v00x/ticker.hpp"
#include "ch32v00x/tim.hpp"
#include "ch32v00x/usart.hpp"
#include "util/print.hpp"
#include "util/testbench.hpp"
#include "util/test_wait.hpp"

#include "board.hpp"

using P = brio::Ch32v00xPlatform<>;
using SysClock = brio::Clock<brio::ClockSource::pll, 48'000'000>;
constexpr SysClock clock;

namespace {

using namespace brio;

using Serial = Uart<1, P, 64, 128>;
constexpr Serial serial;

using T1 = Tim<1>;
using T2 = Tim<2>;

TestBench<Serial> bench;

volatile uint32_t t1_updates = 0;
volatile uint32_t t2_updates = 0;

/// The suite's ruler (util/test_wait.hpp): the kernel ticker's own
/// cycles(), the tick count and the counter's position composed right
/// across the reload (util/cycle_count.hpp); it wraps at 2^32, so only
/// differences are used. The windows are spin_us() on it - EXACT windows:
/// a wait on the millisecond count starts at a random point inside a
/// millisecond and is short by up to one, which at 1000 events a window
/// reads as five missing. Valid under a mask for a span under one tick
/// period (cycles() folds the one reload STK's flag records).
struct Ruler {
    static uint32_t now() { return Ticker::cycles(); }
    static constexpr uint32_t hz() { return SysClock::hz; }
};

/// Every console byte off the wire, bounded (util/test_wait.hpp);
/// false when the console did not go idle within 200 ms. Letter e, the
/// CH32V006's alone, is its one caller.
[[maybe_unused]] bool console_drain() { return brio::console_drain<Ruler, Serial>(); }

void all_off() {
    Pfic::disable(T1::update_irq());
    Pfic::disable(T2::update_irq());
    Pfic::disable(Irq::dma1_channel1);
    T1::init();
    T2::init();
#if BRIO_CH32_HAS_TIM3
    Tim3::init();
#endif
    DmaChannel<1>::stop();
    t1_updates = 0;
    t2_updates = 0;
}

// ===========================================================================
// a - the blocks
// ===========================================================================

void ta_blocks() {
    all_off();
    print(serial, "  TIM1: CTLR1=", hex(T1::regs().CR1), " ATRLR=", hex(T1::regs().ARR), " BDTR=",
          hex(T1::regs().BDTR), "; TIM2: ATRLR=", hex(T2::regs().ARR), " DTCR=", hex(T2::regs().BDTR));
#if BRIO_CH32_HAS_TIM3
    print(serial, "; TIM3: CTLR1=", hex(Tim3::regs().CTLR1), " ATRLR=", hex(Tim3::regs().ATRLR), crlf);
    bench.verdict("the reset values are the tables' (ATRLR 0xFFFF on all three, the rest zero)",
                  T1::regs().CR1 == 0u && T1::regs().ARR == 0xFFFFu && T1::regs().BDTR == 0u &&
                      T2::regs().ARR == 0xFFFFu && Tim3::regs().ATRLR == 0xFFFFu);
    bench.verdict("the facts as refusals: a repetition on TIM2, a break on TIM2, a pair dead time on "
                  "TIM1, TIM3's DMA request off channels 3 and 4",
                  !T2::configure({.period = 10, .repetition = 1}) && !T2::break_dead_time({}) &&
                      !T1::pair_dead_time(0, {.ticks = 2}) && !Tim3::dma_request(0, true) &&
                      Tim3::dma_request(2, true));
    // 17 is one past DTCR's sixteen; 257 is 1 in eight bits.
    bench.verdict("a dead time out of range is refused, TIM2's register as it was",
                  !TimPairPwm<T2, 0, 1000>::setup(0, 17) && !TimPairPwm<T2, 0, 1000>::setup(0, 257) &&
                      T2::regs().BDTR == 0u && T2::regs().ARR == 0xFFFFu);
#else
    print(serial, " (this part has no TIM3, and no dead time on TIM2)", crlf);
    bench.verdict("the reset values are the tables' (ATRLR 0xFFFF on both, the rest zero)",
                  T1::regs().CR1 == 0u && T1::regs().ARR == 0xFFFFu && T1::regs().BDTR == 0u &&
                      T2::regs().ARR == 0xFFFFu);
    bench.verdict("the facts as refusals: a repetition on TIM2, a break on TIM2, a pair dead time on "
                  "TIM1 and on TIM2",
                  !T2::configure({.period = 10, .repetition = 1}) && !T2::break_dead_time({}) &&
                      !T1::pair_dead_time(0, {.ticks = 2}) && !T2::pair_dead_time(0, {.ticks = 2}));
#endif
    // CTLR1's top bits are WCH's own: a verb of theirs writes them, and the
    // driver's configure() writes the fields it knows and keeps these. OE_MODE
    // is the CH32V006's: Reserved on the CH32V003 (its RM 10.4.1), and left
    // at its reset there.
    T1::capture_extras(true, true);
    T1::outputs_float_when_stopped(BRIO_CH32_HAS_TIM3 != 0);
    constexpr uint32_t top_bits = tim_caplvl | tim_capov | (BRIO_CH32_HAS_TIM3 != 0 ? tim_oe_mode : 0u);
    (void)T1::configure({.prescaler = 47, .period = 999, .alignment = TimAlignment::center_up,
                         .clock_division = TimClockDivision::div2, .auto_reload_preload = true,
                         .repetition = 3});
    print(serial, "  TIM1 configured: CTLR1=", hex(T1::regs().CR1), " PSC=", T1::prescaler(), " ATRLR=",
          T1::period(), " RPTCR=", T1::repetition(), " CNT=", T1::count(), crlf);
    bench.verdict("CAPLVL, CAPOV and OE_MODE where it exists survive configure(), whose own fields land",
                  T1::prescaler() == 47u && T1::period() == 999u && T1::repetition() == 3u &&
                      T1::regs().CR1 == (tim_arpe | (2u << 5) | (1u << 8) | top_bits));
    all_off();
}

// ===========================================================================
// d - the table's links and lines
// ===========================================================================

void td_cross() {
    all_off();
    // TIM1 updates at 10 kHz (PSC 47, ATRLR 99) on TRGO; TIM2 counts them,
    // and TIM1's own vector counts the same updates. The window is 100 ms on
    // the core's counter: 1000 updates, one more or less for where the window
    // cuts and one for the enable's and the stop's own instructions.
    (void)T1::configure({.prescaler = 47, .period = 99});
    (void)T1::master(TimMasterMode::update);
    (void)TimEventCounter<T2>::setup(TimTrigger::itr0);
    T1::interrupts(T1::update_interrupt, true);
    Pfic::enable(T1::update_irq());
    T1::enable(true);
    brio::spin_us<Ruler>(100'000);
    T1::enable(false);
    Pfic::disable(T1::update_irq());
    const uint32_t counted = TimEventCounter<T2>::count();
    print(serial, "  TIM1's updates in 100 ms: ", counted, " on TIM2's ITR0, ", t1_updates,
          " in tim1_up_handler (1000 expected)", crlf);
    bench.verdict("TIM2 counts TIM1's updates on ITR0", counted >= 998u && counted <= 1002u);
    bench.verdict("and TIM1's update vector counts the same", t1_updates >= 998u && t1_updates <= 1002u);

    // The other way: TIM2 updates at 5 kHz, TIM1 counts on ITR1.
    all_off();
    (void)T2::configure({.prescaler = 47, .period = 199});
    (void)T2::master(TimMasterMode::update);
    (void)TimEventCounter<T1>::setup(TimTrigger::itr1);
    T2::interrupts(T2::update_interrupt, true);
    Pfic::enable(T2::update_irq());
    T2::enable(true);
    brio::spin_us<Ruler>(100'000);
    T2::enable(false);
    Pfic::disable(T2::update_irq());
    const uint32_t counted2 = TimEventCounter<T1>::count();
    print(serial, "  TIM2's updates in 100 ms: ", counted2, " on TIM1's ITR1, ", t2_updates,
          " in tim2_handler (500 expected)", crlf);
    bench.verdict("TIM1 counts TIM2's updates on ITR1", counted2 >= 498u && counted2 <= 502u);
    bench.verdict("and TIM2's vector counts the same", t2_updates >= 498u && t2_updates <= 502u);
    all_off();
}

// ===========================================================================
// e - TIM3
// ===========================================================================

#if BRIO_CH32_HAS_TIM3
void te_tim3() {
    all_off();
    // TIM1's TRGO at 10 kHz clocks TIM3 (external clock mode 1).
    (void)T1::configure({.prescaler = 47, .period = 99});
    (void)T1::master(TimMasterMode::update);
    (void)Tim3::configure({.period = 0xFFFF, .clocked_by_tim1 = true});
    Tim3::enable(true);
    T1::enable(true);
    brio::spin_us<Ruler>(100'000);
    const uint16_t counted = Tim3::count();
    T1::enable(false);
    Tim3::enable(false);
    print(serial, "  TIM3 clocked by TIM1's trigger: ", counted, " in 100 ms (1000 expected)", crlf);
    bench.verdict("TIM3 counts TIM1's trigger in external clock mode 1", counted >= 998u && counted <= 1002u);

    // TIM3 on CK_INT (48 MHz, no prescaler), 48000 counts a period. The
    // console silent first, then the window masked, so nothing but
    // delay_us sits between the reads; delay_us works under the mask (it
    // counts STK cycles, and 500 us is under its one-period cap). The
    // counter wraps at 48000, so the difference is taken modulo it.
    console_drain();
    (void)Tim3::configure({.period = 47999});   // 1 kHz updates
    Tim3::enable(true);
    uint16_t a = 0;
    uint16_t b = 0;
    {
        InterruptGuard guard;
        a = Tim3::count();
        (void)delay_us(clock, 500);
        b = Tim3::count();
    }
    Tim3::enable(false);
    const uint32_t on_ck_int = (b + 48'000UL - a) % 48'000UL;
    print(serial, "  TIM3 on CK_INT: ", on_ck_int, " counts in 500 us (24000 expected)", crlf);
    // The bound: delay_us is never early, so at least 24000 counts; late
    // by its own entry, exit and last poll, which letter d of
    // test_ch32_platform holds under 400 cycles for delay_us(100), plus
    // the two count reads, a few cycles each.
    bench.verdict("TIM3 counts HCLK undivided (13.2.3: no prescaler)", on_ck_int >= 24'000u && on_ck_int <= 24'400u);

    // Channel 3's match as a DMA request: DMA channel 1 (table 8-2) moves
    // one word per match from a source into a sink, no CPU in the path -
    // that is the chapter's promise (13.3.1). MEASURED: the request
    // serves ONE transfer after a reset of the block and never another
    // (letter x probes what might re-arm it: nothing but the RCC reset
    // pulse). The verdict records the count either way.
    static const uint32_t source = 0xC0FFEE01u;
    static volatile uint32_t sink = 0;
    uint16_t served_max = 0;
    for (uint8_t preload = 0; preload < 2u; ++preload) {
        sink = 0;
        DmaChannel<1>::stop();
        Tim3::reset();
        (void)Tim3::configure({.period = 4799});   // 10 kHz
        (void)Tim3::compare_preload(2, preload != 0u);
        (void)Tim3::set_compare(2, 100);
        (void)Tim3::dma_request(2, true);
        const bool loaded = DmaChannel<1>::load(DmaTransfer{
            .peripheral = &sink, .memory = const_cast<uint32_t*>(&source), .count = 1000,
            .config = {.direction = DmaDirection::memory_to_peripheral, .memory_to_memory = false,
                       .peripheral_increment = false, .memory_increment = false,
                       .peripheral_width = DmaWidth::word, .memory_width = DmaWidth::word}});
        Tim3::enable(true);
        // 300 ms: three times the 100 ms a paced run of 1000 takes.
        const auto took = brio::cycles_until<Ruler>([] { return DmaChannel<1>::flag(DmaFlag::complete); },
                                                    300'000);
        const uint32_t took_us = took.value_or(brio::us_cycles<Ruler>(300'000)) / 48u;
        const uint16_t left = DmaChannel<1>::count();
        Tim3::enable(false);
        (void)Tim3::dma_request(2, false);
        DmaChannel<1>::stop();
        const uint16_t served = static_cast<uint16_t>(1000u - left);
        print(serial, "  TIM3 CH3 match -> DMA channel 1 (OC3PE ", preload, "): ", served, " of 1000 requests served in ",
              took_us / 1000u, " ms (100 expected for 1000), sink=", hex(sink), crlf);
        if (loaded && served > served_max) {
            served_max = served;
        }
    }
    print(serial, "  -> ", served_max == 1u
                               ? "TIM3'S DMA REQUEST IS ONE-SHOT ON THIS SILICON: one transfer at the first "
                                 "match after a reset of the block, none after (letter x)"
                               : (served_max >= 997u ? "TIM3's match paces the channel as 13.3.1 says"
                                                     : "an unexpected count"),
          crlf);
    bench.verdict("TIM3's channel 3 match reaches DMA channel 1 (the sink holds the source) - how often "
                  "is the finding above",
                  served_max >= 1u && sink == source);
    all_off();
}

#endif

// ===========================================================================
// x - TIM3's DMA request, probed (outside z)
// ===========================================================================

#if BRIO_CH32_HAS_TIM3
void tx_tim3_dma_probe() {
    bench.figures_only("figures for a person to read: no bound judges them");
    all_off();
    static const uint32_t source = 0xC0FFEE01u;
    static volatile uint32_t sink = 0;
    struct Variant {
        const char* name;
        uint8_t ch;
        uint16_t period;
        uint16_t compare;
        bool by_tim1;
    };
    const Variant variants[] = {
        {"ch3 cmp 100 of 4799", 2, 4799, 100, false},
        {"ch4 cmp 100 of 4799", 3, 4799, 100, false},
        {"ch3 cmp 4799 of 4799 (the top)", 2, 4799, 4799, false},
        {"ch3 cmp 0 of 4799", 2, 4799, 0, false},
        {"ch3 cmp 50 of 99, clocked by TIM1 at 10 kHz", 2, 99, 50, true},
    };
    for (const auto& v : variants) {
        all_off();
        if (v.by_tim1) {
            (void)T1::configure({.prescaler = 47, .period = 99});
            (void)T1::master(TimMasterMode::update);
            T1::enable(true);
        }
        sink = 0;
        (void)Tim3::configure({.period = v.period, .clocked_by_tim1 = v.by_tim1});
        (void)Tim3::set_compare(v.ch, v.compare);
        (void)Tim3::dma_request(v.ch, true);
        using Ch1 = DmaChannel<1>;
        using Ch4 = DmaChannel<4>;
        const DmaTransfer t{.peripheral = &sink, .memory = const_cast<uint32_t*>(&source), .count = 1000,
                            .config = {.direction = DmaDirection::memory_to_peripheral,
                                       .peripheral_increment = false, .memory_increment = false,
                                       .peripheral_width = DmaWidth::word, .memory_width = DmaWidth::word}};
        if (v.ch == 2u) { Ch1::stop(); (void)Ch1::load(t); } else { Ch4::stop(); (void)Ch4::load(t); }
        Tim3::enable(true);
        brio::spin_us<Ruler>(100'000);
        const uint16_t left = v.ch == 2u ? Ch1::count() : Ch4::count();
        const uint16_t dmaen = Tim3::regs().DMAINTENR;
        const uint16_t cnt = Tim3::count();
        // Re-arm the request bit and look again: a self-clearing enable
        // would serve one more.
        (void)Tim3::dma_request(v.ch, false);
        (void)Tim3::dma_request(v.ch, true);
        brio::spin_us<Ruler>(100'000);
        const uint16_t left2 = v.ch == 2u ? Ch1::count() : Ch4::count();
        Tim3::enable(false);
        print(serial, "  ", v.name, ": ", 1000u - left, " served in 100 ms, DMAINTENR=", hex(dmaen), " CNT=", cnt,
              "; after re-arming CCxDE: ", 1000u - left2, " total", crlf);
    }
    // The transfer aimed at the timer's OWN compare register - the F1
    // lineage clears a channel's event by an access to CHxCVR, and a
    // request that is never cleared may be one the controller serves
    // once.
    for (uint8_t which = 0; which < 2u; ++which) {
        all_off();
        static const uint16_t value = 100;
        using Ch1 = DmaChannel<1>;
        Ch1::stop();
        volatile void* target = nullptr;
        if (which == 0u) {
            (void)Tim3::configure({.period = 4799});
            (void)Tim3::set_compare(2, 100);
            (void)Tim3::dma_request(2, true);
            target = &Tim3::regs().CH3CVR;
        } else {
            (void)T2::configure({.prescaler = 0, .period = 4799});
            (void)T2::output_channel(2, {.mode = TimOutputMode::frozen, .compare = 100, .enable = false});
            T2::interrupts(T2::compare_dma(2), true);
            target = T2::ccr_address(2);
        }
        (void)Ch1::load(DmaTransfer{.peripheral = target, .memory = const_cast<uint16_t*>(&value), .count = 1000,
                                    .config = {.direction = DmaDirection::memory_to_peripheral,
                                               .peripheral_increment = false, .memory_increment = false,
                                               .peripheral_width = DmaWidth::half, .memory_width = DmaWidth::half}});
        if (which == 0u) { Tim3::enable(true); } else { T2::enable(true); }
        brio::spin_us<Ruler>(100'000);
        const uint16_t left = Ch1::count();
        print(serial, "  ", which == 0u ? "TIM3 ch3" : "TIM2 ch3", " match -> DMA ch1 writing the timer's own CHxCVR: ",
              1000u - left, " served in 100 ms", crlf);
    }
    // And TIM2's request aimed at a plain sink: served once (an edge
    // the controller latched) or for ever (a level held high)?
    {
        all_off();
        static const uint16_t value2 = 100;
        static volatile uint16_t sink2 = 0;
        using Ch1 = DmaChannel<1>;
        Ch1::stop();
        (void)T2::configure({.prescaler = 0, .period = 4799});
        (void)T2::output_channel(2, {.mode = TimOutputMode::frozen, .compare = 100, .enable = false});
        T2::interrupts(T2::compare_dma(2), true);
        (void)Ch1::load(DmaTransfer{.peripheral = &sink2, .memory = const_cast<uint16_t*>(&value2), .count = 1000,
                                    .config = {.direction = DmaDirection::memory_to_peripheral,
                                               .peripheral_increment = false, .memory_increment = false,
                                               .peripheral_width = DmaWidth::half, .memory_width = DmaWidth::half}});
        T2::enable(true);
        brio::spin_us<Ruler>(100'000);
        const uint16_t left = Ch1::count();
        const bool cc3if = T2::flag(T2::compare_flag(2));
        print(serial, "  TIM2 ch3 match -> DMA ch1 writing a plain sink: ", 1000u - left, " served in 100 ms, CC3IF ",
              cc3if ? "standing" : "clear", crlf);
        // Cleared by software every period: does the request come back?
        T2::clear_flags(T2::compare_flag(2));
        const uint16_t before = Ch1::count();
        for (uint8_t k = 0; k < 10u; ++k) {
            brio::spin_us<Ruler>(100);   // one period
            T2::clear_flags(T2::compare_flag(2));
        }
        const uint16_t after = Ch1::count();
        print(serial, "  ... with CC3IF cleared by software every period: ", before - after, " more served in 10 periods",
              crlf);
    }
    // TIM3 again, the compare register REWRITTEN by software every
    // period: a request re-armed by the write would serve one more each
    // time. And CCxDE toggled every period, the same question.
    {
        all_off();
        static const uint32_t src3 = 0x11223344u;
        static volatile uint32_t sink3 = 0;
        using Ch1 = DmaChannel<1>;
        Ch1::stop();
        (void)Tim3::configure({.period = 4799});
        (void)Tim3::set_compare(2, 100);
        (void)Tim3::dma_request(2, true);
        (void)Ch1::load(DmaTransfer{.peripheral = &sink3, .memory = const_cast<uint32_t*>(&src3), .count = 1000,
                                    .config = {.direction = DmaDirection::memory_to_peripheral,
                                               .peripheral_increment = false, .memory_increment = false,
                                               .peripheral_width = DmaWidth::word, .memory_width = DmaWidth::word}});
        Tim3::enable(true);
        brio::spin_us<Ruler>(1'000);
        const uint16_t a0 = Ch1::count();
        for (uint8_t k = 0; k < 10u; ++k) {
            brio::spin_us<Ruler>(100);
            (void)Tim3::set_compare(2, 100);
        }
        const uint16_t a1 = Ch1::count();
        for (uint8_t k = 0; k < 10u; ++k) {
            brio::spin_us<Ruler>(100);
            (void)Tim3::dma_request(2, false);
            (void)Tim3::dma_request(2, true);
        }
        const uint16_t a2 = Ch1::count();
        for (uint8_t k = 0; k < 10u; ++k) {
            brio::spin_us<Ruler>(100);
            Tim3::enable(false);
            Tim3::enable(true);
        }
        const uint16_t a3 = Ch1::count();
        for (uint8_t k = 0; k < 10u; ++k) {
            brio::spin_us<Ruler>(100);
            Tim3::set_count(0);
        }
        const uint16_t a4 = Ch1::count();
        volatile uint16_t sinkr = 0;
        for (uint8_t k = 0; k < 10u; ++k) {
            brio::spin_us<Ruler>(100);
            sinkr = Tim3::compare(2);   // a READ of the compare register
        }
        const uint16_t a5 = Ch1::count();
        for (uint8_t k = 0; k < 10u; ++k) {
            brio::spin_us<Ruler>(100);
            Tim3::regs().DMAINTENR = Tim3::regs().DMAINTENR;   // a write of the enable register as it stands
            Tim3::regs().CTLR1 = Tim3::regs().CTLR1;
        }
        const uint16_t a6 = Ch1::count();
        for (uint8_t k = 0; k < 10u; ++k) {
            brio::spin_us<Ruler>(100);
            Tim3::reset();   // the RCC pulse, then the same configuration again
            (void)Tim3::configure({.period = 4799});
            (void)Tim3::set_compare(2, 100);
            (void)Tim3::dma_request(2, true);
            Tim3::enable(true);
        }
        const uint16_t a7 = Ch1::count();
        Tim3::enable(false);
        (void)sinkr;
        print(serial, "  TIM3 ch3 -> DMA: ", 1000u - a0, " at the start; +", a0 - a1, " with CH3CVR rewritten each "
              "period; +", a1 - a2, " with CC3DE toggled; +", a2 - a3, " with CEN toggled; +", a3 - a4,
              " with CNT zeroed; +", a4 - a5, " with CH3CVR read; +", a5 - a6, " with CTLR1/DMAINTENR rewritten; +",
              a6 - a7, " with the RCC reset pulse and a reconfiguration", crlf);
    }
    // The control: the same block loaded with NO request enabled anywhere.
    {
        all_off();
        static const uint32_t src4 = 0x55AA55AAu;
        static volatile uint32_t sink4 = 0;
        using Ch1 = DmaChannel<1>;
        using Ch4 = DmaChannel<4>;
        Ch1::stop();
        Ch4::stop();
        const DmaTransfer t{.peripheral = &sink4, .memory = const_cast<uint32_t*>(&src4), .count = 1000,
                            .config = {.direction = DmaDirection::memory_to_peripheral,
                                       .peripheral_increment = false, .memory_increment = false,
                                       .peripheral_width = DmaWidth::word, .memory_width = DmaWidth::word}};
        (void)Ch1::load(t);
        brio::spin_us<Ruler>(1'000);
        const uint16_t l1 = Ch1::count();
        Ch1::stop();
        sink4 = 0;
        (void)Ch4::load(t);
        brio::spin_us<Ruler>(1'000);
        const uint16_t l4 = Ch4::count();
        Ch4::stop();
        print(serial, "  CONTROL, no request enabled anywhere: DMA ch1 served ", 1000u - l1, ", ch4 served ", 1000u - l4,
              " (sink=", hex(sink4), ")", crlf);
    }
    all_off();
    print(serial, "  (a probe: no verdict)", crlf);
}
#endif

void banner() {
    print(serial, crlf, "test_ch32_tim - ", device::part_name, " TIM1, TIM2 and TIM3 (RM ch. 11, 12, 13)", crlf);
    bench.menu();
}

} // namespace

BRIO_CH32_VECTOR(systick_handler) { brio::Ticker::tick(); }
BRIO_CH32_VECTOR(usart1_handler) { (void)Serial::isr(); }
BRIO_CH32_VECTOR(tim1_up_handler) {
    if ((T1::isr() & T1::update_flag) != 0u) {
        t1_updates = t1_updates + 1u;
    }
}
BRIO_CH32_VECTOR(tim2_handler) {
    if ((T2::isr() & T2::update_flag) != 0u) {
        t2_updates = t2_updates + 1u;
    }
}

int main() {
    const bool clock_ok = SysClock::init();
    const bool serial_ok = Serial::init(clock, 115200);
    const bool tick_ok = brio::Ticker::init(clock);
    brio::enable_interrupts();
    bench.letter('a', "the blocks: reset values, the facts as refusals, CTLR1's top bits", ta_blocks);
    bench.letter('d', "the table's links and lines: ITR both ways, each update vector", td_cross);
#if BRIO_CH32_HAS_TIM3
    bench.letter('e', "TIM3: clocked by TIM1, on CK_INT, its match pacing a DMA channel", te_tim3);
#endif
#if BRIO_CH32_HAS_TIM3
    bench.letter('x', "TIM3's DMA request probed five ways (no verdict)", tx_tim3_dma_probe, false);
#endif

    if (serial_ok) {
        brio::print(serial, brio::crlf, "boot: clk=", clock_ok ? "PLL48" : "FAILED",
                    " tick=", tick_ok ? "STK" : "FAILED", brio::crlf);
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
        brio::print(serial, "  stack: ", brio::stack_untouched(), " B never touched", brio::crlf);
        bench.prompt();
    }
}
