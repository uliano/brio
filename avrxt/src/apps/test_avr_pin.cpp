// test_avr_pin - the PORT test SUITE for the AVR DA/DB target: pin
// interrupts (senses, flags, the one-vector-per-port pattern), the
// one-store PinConfig, pull-up, input disable, the multi-pin engine
// through PinSet across two ports, the Port<L> mask verbs and slew
// limit, the PinRef descriptor. Reference test of avrxt/pin.hpp
// (docs/avrxt/port.md): keep it passing.
//
// Bench diagnostic, NOT a kernel app (sequential, blocking). Console
// on USART2 ALT1 (PF4/PF5) at 460800. No wires: an OUTPUT pin whose
// input buffer stays on senses its own edges, so the test drives the
// pins it watches (PD3, PC6, PC7 - all free on this bench).
//
// Commands: ? | 1 senses | 2 level | 3 invert | 4 flags | 5 pullup
// | 6 input off | 7 multi-pin | 8 port verbs | 9 PinRef | a all
// Not testable here: INLVL thresholds and the slew rate (analog
// levels / a scope), the fully-async wake (needs a standby sleep),
// the buttons PA2..PA5 (a human finger).
//
// On a part with pin event SLOTS (the AVR EA, PORTx.EVGENCTRLA) letter e
// routes PD3 through PORTD's slot 1 onto an event channel counted by a
// TCB, reads the slot back, and re-selects the slot to a quiet pin; the
// count must follow the selection (slot 0, never routed here, must read
// its reset PIN0 throughout). On the AVR EA board PC6/PC7 are
// jumpered to PE2/PE3 (and on to the partner board): PE2/PE3 stay inputs
// with no pull, so driving PC6/PC7 drives the net alone - provided the
// partner leaves it alone. The letters that drive PC6/PC7 (4, 7, 8, 9)
// first look at the two nets with this chip's pull-ups on, and skip when
// either reads low (something outside holds it); a partner driving a net
// high reads as the pull-up does and is not seen. Every letter hands the
// pads back as it found them: inputs, no pull (quiesce()).

// build: boards = db48,db64,da48,ea48
// build: monitor_speed = 460800

#include <avr/interrupt.h>
#include <stdint.h>

#include "avrxt/clock.hpp"
#include "avrxt/delay.hpp"
#include "avrxt/evsys.hpp"
#include "avrxt/pin.hpp"
#include "avrxt/tcb.hpp"
#include "avrxt/usart.hpp"
#include "avrxt/userrow.hpp"
#include "util/print.hpp"

#include "board.hpp"

using SysClock = board::Clock;   // the board's HF source (board.hpp)
constexpr SysClock clock;

namespace {

using namespace brio;

using Serial = Uart<2, Route::alt1>;
constexpr Serial serial;

using D3 = Pin<'D', 3>;
using C6 = Pin<'C', 6>;
using C7 = Pin<'C', 7>;

volatile uint16_t d3_irqs = 0, c6_irqs = 0, c7_irqs = 0;
/// Letter 9: the PORTD vector raises PC7 on its d3_irqs-th entry (0 =
/// never).
volatile uint16_t c7_set_at = 0;

void clear_irqs() {
    cli();
    c7_irqs = 0;
    c6_irqs = c7_irqs;
    d3_irqs = c6_irqs;
    sei();
}

uint8_t passed = 0, failed = 0, skipped = 0;
void verdict(const char* name, bool ok) {
    if (ok) ++passed; else ++failed;
    print(serial, "  ", ok ? "PASS" : "FAIL", "  ", name, crlf);
}
/// A check this board cannot run, counted apart from passes and failures
/// in TestBench's grammar (util/testbench.hpp, "SKIP  <reason>").
void skip(const char* reason) {
    if (skipped != 0xFFu) ++skipped;
    print(serial, "  SKIP  ", reason, crlf);
}
/// A tally line: "N pass, M fail", then ", K skipped" when K is not zero.
void tally(const char* head, uint16_t p, uint16_t f, uint16_t s) {
    print(serial, head, p, " pass, ", f, " fail");
    if (s != 0u) print(serial, ", ", s, " skipped");
    print(serial, crlf);
}
/// n edges >= 4 CLK_PER apart (the partially-async dead-time is 3).
void toggle_d3(uint8_t n) {
    for (uint8_t i = 0; i < n; ++i) {
        D3::toggle();
        delay_us(clock, 2);
    }
}

void quiesce() {
    D3::configure({}); C6::configure({}); C7::configure({});
    D3::input(); C6::input(); C7::input();
    Port<'D'>::clear_flags(0xFF); Port<'C'>::clear_flags(0xFF);
    clear_irqs();
}

/// Whether PC6 and PC7 are free to drive: both read high with this chip's
/// pull-ups on, after 20 us (a pull-up of tens of kilohms into a net of
/// tens of picofarads settles in microseconds). A net that reads low is held by
/// something outside - on the AVR EA board the jumper to PE2/PE3 and the
/// partner board beyond - and the letter skips with that reason instead
/// of driving against it. A net driven high from outside reads like the
/// pull-up and passes. The pads are handed back with no pull.
bool partner_nets_idle() {
    C6::input(); C7::input();
    C6::configure({.pull = PinPull::up});
    C7::configure({.pull = PinPull::up});
    delay_us(clock, 20);
    const bool idle = C6::read() && C7::read();
    C6::configure({}); C7::configure({});
    if (!idle) {
        skip("PC6/PC7 read low with the pull-ups on: a net held from outside (on the AVR EA "
             "board, PE2/PE3 and the partner board), not driven by this letter");
    }
    return idle;
}

// ---- 1: the edge senses -----------------------------------------------------------
void t1_senses() {
    print(serial, "1 senses on PD3 (an output senses its own edges)", crlf);
    quiesce();
    D3::output(); D3::clear();
    struct Case { const char* name; PinSense s; uint16_t expect; };
    const Case cases[] = {
        {"rising: 10 per 10 periods", PinSense::rising, 10},
        {"falling: 10", PinSense::falling, 10},
        {"both: 20", PinSense::both, 20},
        {"none: 0", PinSense::none, 0},
    };
    for (const Case& c : cases) {
        D3::clear();
        D3::sense(c.s);
        D3::clear_flag();                          // an ISC change may fake one (18.3.3)
        clear_irqs();
        toggle_d3(20);                             // 10 full periods
        print(serial, "  ", c.name, " -> ", d3_irqs, crlf);
        verdict(c.name, d3_irqs == c.expect);
    }
    quiesce();
}

// ---- 2: the low level re-fires ----------------------------------------------------
void t2_level() {
    print(serial, "2 level_low on PD3: re-fires while low, quiet while high", crlf);
    quiesce();
    D3::output(); D3::set();                       // high: level_low is quiet
    D3::configure({.sense = PinSense::level_low});
    D3::clear_flag();
    clear_irqs();
    delay_us(clock, 50);
    const uint16_t while_high = d3_irqs;
    D3::clear();                                   // low: the storm
    delay_cycles(480);                             // ~20 us nominal (the ISRs stretch it)
    D3::set();                                     // high again: it must stop
    const uint16_t stormed = d3_irqs;
    delay_us(clock, 50);
    const uint16_t after = d3_irqs;
    print(serial, "  high: ", while_high, ", low window: ", stormed, ", after: ", after, crlf);
    verdict("quiet while high", while_high == 0);
    verdict("re-fires while low (> 5)", stormed > 5);
    verdict("stops when high again", after == stormed);
    quiesce();
}

// ---- 3: INVEN and the senses ------------------------------------------------------
void t3_invert() {
    print(serial, "3 rising sense + INVEN = counts the physical falling edges", crlf);
    quiesce();
    D3::output(); D3::set();                       // physical high = logical low (inverted)
    D3::configure({.invert = true, .sense = PinSense::rising});
    D3::clear_flag();
    clear_irqs();
    toggle_d3(20);                                 // 10 physical falls = 10 logical rises
    print(serial, "  logical rising in 10 periods: ", d3_irqs, crlf);
    verdict("10 counts on the inverted edge", d3_irqs == 10);
    quiesce();
}

// ---- 4: the flags are write-1-to-clear --------------------------------------------
void t4_flags() {
    print(serial, "4 INTFLAGS: one pin's clear must not eat the other's flag", crlf);
    quiesce();
    if (!partner_nets_idle()) {
        quiesce();
        return;
    }
    C6::output(); C7::output(); C6::clear(); C7::clear();
    // senses on, INTERRUPTS observed via flags only: keep the vector
    // quiet by clearing inside the ISR? No - the ISR would take them.
    // So: fire with the flags read in the ISR path disabled - use the
    // counters instead, then re-fire with the ISR counting.
    C6::configure({.sense = PinSense::rising});
    C7::configure({.sense = PinSense::rising});
    cli();                                         // hold the ISR off: raw flag semantics
    C6::set(); C7::set();
    delay_us(clock, 2);
    const uint8_t both = Port<'C'>::flags();
    C6::clear_flag();                              // plain W1C store
    delay_us(clock, 1);                            // the clear lands a cycle later:
                                                   // a back-to-back read still sees
                                                   // the old flags (measured)
    const uint8_t after = Port<'C'>::flags();
    Port<'C'>::clear_flags(0xFF);
    sei();
    print(serial, "  flags: ", hex(both), " -> after PC6 clear: ", hex(after), crlf);
    verdict("both flags set", (both & 0xC0) == 0xC0);
    verdict("clearing PC6 leaves PC7 (no RMW eating W1C)", (after & 0xC0) == 0x80);
    quiesce();
}

// ---- 5: pull-up -------------------------------------------------------------------
void t5_pullup() {
    print(serial, "5 pull-up on an input reads high", crlf);
    quiesce();
    D3::input();
    D3::configure({.pull = PinPull::up});
    delay_us(clock, 5);
    verdict("PD3 with pull-up reads 1", D3::read());
    D3::configure({});
    quiesce();
}

// ---- 6: input disable -------------------------------------------------------------
void t6_input_off() {
    print(serial, "6 input_disable freezes IN (the pad keeps its analog life)", crlf);
    quiesce();
    D3::output(); D3::set();
    delay_us(clock, 2);
    verdict("IN follows OUT while the buffer is on", D3::read());
    D3::sense(PinSense::input_disable);
    D3::clear();                                   // the PAD goes low ...
    delay_us(clock, 5);
    const bool frozen = D3::read();
    D3::sense(PinSense::none);                     // buffer back on
    delay_us(clock, 2);
    const bool live = D3::read();
    print(serial, "  IN with buffer off: ", frozen ? 1 : 0, ", back on: ", live ? 1 : 0, crlf);
    verdict("IN frozen at the last value with the buffer off", frozen);
    verdict("IN live again with the buffer on", !live);
    quiesce();
}

// ---- 7: the multi-pin engine across two ports -------------------------------------
void t7_multipin() {
    print(serial, "7 PinSet{PD3, PC6, PC7}.configure: one setting, two ports, one shot", crlf);
    quiesce();
    if (!partner_nets_idle()) {
        quiesce();
        return;
    }
    using Set = PinSet<D3, C6, C7>;
    static_assert(Set::port_mask<'D'>() == 0x08 && Set::port_mask<'C'>() == 0xC0);
    const PinConfig cfg{.pull = PinPull::up, .sense = PinSense::both};
    Set::configure(cfg);
    const uint8_t want = pin_ctrl_byte(cfg);
    verdict("PD3 PINCTRL matches", D3::pinctrl() == want);
    verdict("PC6 PINCTRL matches", C6::pinctrl() == want);
    verdict("PC7 PINCTRL matches", C7::pinctrl() == want);
    // and they are alive: an edge on each port counts
    D3::output(); C6::output();
    Port<'D'>::clear_flags(0xFF); Port<'C'>::clear_flags(0xFF);
    clear_irqs();
    D3::toggle(); C6::toggle();
    delay_us(clock, 5);
    print(serial, "  after one toggle each: PD3 ", d3_irqs, ", PC6 ", c6_irqs, crlf);
    verdict("both ports interrupt", d3_irqs == 1 && c6_irqs == 1);
    quiesce();
}

// ---- 8: the Port verbs ------------------------------------------------------------
void t8_port() {
    print(serial, "8 Port<'C'> mask verbs and the slew limit", crlf);
    quiesce();
    if (!partner_nets_idle()) {
        quiesce();
        return;
    }
    using PC = Port<'C'>;
    PC::dir_set(0xC0);
    PC::out_clear(0xC0);
    PC::out_set(0x40);                             // PC6 high, PC7 low
    delay_us(clock, 2);
    verdict("in() reads the mask (PC6 set)", (PC::in() & 0xC0) == 0x40);
    PC::out_toggle(0xC0);
    delay_us(clock, 2);
    verdict("out_toggle flips both", (PC::in() & 0xC0) == 0x80);
    PC::slew_limit(true);
    verdict("slew limit set", PC::slew_limit());
    PC::slew_limit(false);
    verdict("slew limit cleared", !PC::slew_limit());
    PC::dir_clear(0xC0);
    quiesce();
}

// ---- 9: PinRef, the descriptor a request carries -------------------------------
/// The descriptor as a bus engine holds it: a value only known at run
/// time (noipa keeps the compiler from folding it back into a constant
/// pin, whose SBI/CBI would hide what the descriptor does).
[[gnu::noipa]] void ref_edges(PinRef r, uint8_t pairs) {
    for (uint8_t i = 0; i < pairs; ++i) {
        r.set();
        r.clear();
    }
}

void t9_pinref() {
    print(serial, "9 PinRef on PC6: the edges, the null ref, and an ISR's edge on PC7", crlf);
    quiesce();
    if (!partner_nets_idle()) {
        quiesce();
        return;
    }
    C6::output(); C7::output(); C6::clear(); C7::clear();
    const PinRef r = C6::ref();
    r.set();
    delay_us(clock, 1);
    verdict("set drives PC6 high", C6::read());
    r.clear();
    delay_us(clock, 1);
    verdict("clear drives PC6 low", !C6::read());
    const PinRef none{};
    C7::set();
    none.set();
    none.clear();
    delay_us(clock, 1);
    verdict("a null ref is invalid and touches nothing",
            !none.valid() && C7::read() && !C6::read());
    // The race a read-modify-write of the port's output would lose: a
    // level_low storm on PD3 enters the PORTD vector after every
    // instruction of the main flow (an AVR runs one instruction between
    // two interrupts), and on entry k the vector raises PC7. Swept over
    // k, the entry lands inside every PinRef edge; an edge that read the
    // output before the entry and stored it after would write PC7 low
    // again. One store per edge has no such window.
    D3::output(); D3::set();
    D3::configure({.sense = PinSense::level_low});
    uint8_t lost = 0, short_storm = 0;
    for (uint8_t k = 1; k <= 64; ++k) {
        C7::clear();
        D3::clear_flag();
        clear_irqs();
        c7_set_at = k;
        D3::clear();                               // the storm
        ref_edges(r, 8);
        D3::set();                                 // over
        c7_set_at = 0;
        delay_us(clock, 1);
        if (d3_irqs < k) ++short_storm;
        else if (!C7::read()) ++lost;
    }
    print(serial, "  PC7 raised by the ISR on entries 1..64: undone ", lost,
          " times, storm short ", short_storm, " times", crlf);
    verdict("every placement reached inside the storm", short_storm == 0);
    verdict("no PinRef edge undoes the ISR's edge on the same port", lost == 0);
    quiesce();
}

#if defined(PORT_EVGEN0SEL_gm)
// ---- e: the pin event slot (the AVR EA) -------------------------------------------
// PD3 through PORTD's slot 1 (EvPin<D3, 1>) onto channel 2, the positive
// edges counted by TCB0 clocked by the event (TcbClock::event, CNT the
// count): the route's prepare() selects the pin in the slot before the
// channel is written. Then the slot is re-selected to PD5, held low: the
// same toggling of PD3 must count nothing. The slot's field is read back
// at each step (Port::event_selection).
void te_event_slot() {
    print(serial, "e pin event slot: PD3 via PORTD slot 1 -> channel 2 -> TCB0 count", crlf);
    quiesce();
    using Count = Tcb<0>;
    using Ch = EventChannel<2>;
    using D5 = Pin<'D', 5>;
    D3::output(); D3::clear();
    D5::output(); D5::clear();
    (void)Count::init({.mode = TcbMode::periodic, .clock = TcbClock::event, .compare = 0xFFFF});
    Count::count_on(Ch{});
    Ch::source(EvPin<D3, 1>{});
    const uint8_t sel = Port<'D'>::event_selection(1);
    const uint8_t other = Port<'D'>::event_selection(0);
    Count::count(0);
    for (uint8_t i = 0; i < 10; ++i) {
        D3::set(); delay_us(clock, 2); D3::clear(); delay_us(clock, 2);
    }
    const uint16_t counted = Count::count();
    Ch::source(EvPin<D5, 1>{});
    const uint8_t sel5 = Port<'D'>::event_selection(1);
    Count::count(0);
    for (uint8_t i = 0; i < 10; ++i) {
        D3::set(); delay_us(clock, 2); D3::clear(); delay_us(clock, 2);
    }
    const uint16_t quiet = Count::count();
    print(serial, "  slot 1 -> pin ", sel, " (slot 0 -> pin ", other, "): 10 rises on PD3 counted ",
          counted, "; slot 1 -> pin ", sel5, ": counted ", quiet, crlf);
    verdict("the route selected PD3 in slot 1, slot 0 untouched", sel == 3 && other == 0);
    verdict("the channel carries PD3's level: 10 rises, 10 counts", counted == 10);
    verdict("re-selected to PD5 (low): PD3's rises count nothing", sel5 == 5 && quiet == 0);
    Ch::off();
    Count::disable();
    D5::input();
    quiesce();
}
#endif

using TestFn = void (*)();
struct Test { char key; TestFn fn; };
constexpr Test tests[] = {
    {'1', t1_senses}, {'2', t2_level}, {'3', t3_invert}, {'4', t4_flags},
    {'5', t5_pullup}, {'6', t6_input_off}, {'7', t7_multipin}, {'8', t8_port},
    {'9', t9_pinref},
#if defined(PORT_EVGEN0SEL_gm)
    {'e', te_event_slot},
#endif
};

void run(TestFn fn) {
    passed = failed = 0;
    skipped = 0;
    fn();
    tally("  -> ", passed, failed, skipped);
    print(serial, crlf);
}

void help() {
#if defined(PORT_EVGEN0SEL_gm)
    print(serial, "test_avr_pin: 1 senses | 2 level | 3 invert | 4 flags | 5 pullup | "
                  "6 input off | 7 multi-pin | 8 port verbs | 9 PinRef | e event slot | a all",
          crlf);
#else
    print(serial, "test_avr_pin: 1 senses | 2 level | 3 invert | 4 flags | 5 pullup | "
                  "6 input off | 7 multi-pin | 8 port verbs | 9 PinRef | a all", crlf);
#endif
}

} // namespace

ISR(USART2_RXC_vect) { (void)Serial::rxc(); }
ISR(USART2_DRE_vect) { Serial::dre(); }
ISR(PORTD_PORT_vect) {
    const uint8_t f = brio::Port<'D'>::take_flags();
    if (f & 0x08) {
        d3_irqs = d3_irqs + 1;
        if (d3_irqs == c7_set_at) C7::set();
    }
}
ISR(PORTC_PORT_vect) {
    const uint8_t f = brio::Port<'C'>::take_flags();
    if (f & 0x40) c6_irqs = c6_irqs + 1;
    if (f & 0x80) c7_irqs = c7_irqs + 1;
}

int main() {
    const bool xtal = SysClock::init();
    Serial::init(clock, 460800);
    sei();
    auto board = board_id();
    if (board.empty()) board = "?";
    if constexpr (SysClock::hz == 24'000'000u) {
        print(serial, crlf, "test_avr_pin - PORT test suite (board ", board,
              ", clk=", xtal ? (has_xoschf ? "XTAL" : "EXTCLK") : "OSCHF",
              " 24 MHz, silicon rev ", hex(SYSCFG.REVID), ")", crlf);
    } else {
        print(serial, crlf, "test_avr_pin - PORT test suite (board ", board,
              ", clk=", xtal ? "XTAL" : "OSCHF", " ", SysClock::hz / 1'000'000u,
              " MHz, silicon rev ", hex(SYSCFG.REVID), ")", crlf);
    }
    help();
    print(serial, "> ");
    for (;;) {
        uint8_t c;
        if (!Serial::read_byte(c)) continue;
        if (c == '\r' || c == '\n') continue;
        print(serial, static_cast<char>(c), crlf);
        if (c == '?') { help(); }
        else if (c == 'a' || c == 'A') {
            uint16_t tp = 0, tf = 0, ts = 0;
            for (const Test& t : tests) { run(t.fn); tp += passed; tf += failed; ts += skipped; }
            tally("ALL: ", tp, tf, ts);
        } else {
            bool found = false;
            for (const Test& t : tests) if (t.key == c) { run(t.fn); found = true; }
            if (!found) print(serial, "unknown letter (? for the menu)", crlf);
        }
        print(serial, "> ");
    }
}
