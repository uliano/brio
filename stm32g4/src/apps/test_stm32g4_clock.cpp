// test_stm32g4_clock - the bench suite for the STM32G4's DynamicClock
// (stm32g4/clock.hpp): the rate moved at run time through the power
// manager's clock round, every rate's own sequence, each move between the
// core voltage ranges entered both ways, the drivers that follow the rate,
// a refused round, restore() after a Stop's state staged by hand, and what
// a switch costs.
//
// A test_<target>_<subject> suite is a menu of single-letter tests over
// the console, judged by brio's "ALL: N pass, M fail" grammar
// (util/testbench.hpp owns that grammar).
//
// NOTHING TO WIRE. The console is the board file's USART2, wired to the
// WeAct MiniDebug's virtual COM port. The rulers are the board's 32.768 kHz
// LSE crystal - captured by TIM16 (stm32g4/clock.hpp's LseRuler) - and the
// core's cycle counter. No letter drives PC13 or asks for the key: on this
// package a toggling PC13 disturbs the LSE (ES0430 2.2.8).
//
// THE CLOCK: six rates - 170 MHz in range 1 boost, 150 in range 1 normal,
// 64 in range 1 boost, 26 in range 2, each from the 8 MHz crystal through
// the PLL; the bare crystal's 8 MHz in range 2; the HSI16 in range 1 - with
// the tick, the console and the suite's Gate as users. Every round is the
// power manager's (util/test_rate.hpp's RateRound): a dynamic clock has no
// other switch.
//
// What is exercised, letter by letter:
//   a  the ladder, down and up: each round done, then SWS, the range,
//      the flash's wait states, HPRE, the PLL's ratio and root, the HSE on
//      only where the rate uses it, read back; the rate measured against
//      the LSE (rate_bounds.hpp's bounds)
//   b  every move between two rates, both ways - each of RM0440 6.1.5's
//      transitions between range 1 boost, range 1 normal and range 2 among
//      them - each round done and the registers of the rate reached: the
//      END STATE of each transition; the order of 6.1.5's steps inside it
//      is no letter's (it is the code's, proven where it can be at compile
//      time by test/family_stm32g4/clock.cpp's ahb_transition() cases)
//   c  the users at each rate with no new init(): the tick's reload and
//      100 ticks against the cycle counter, delay_us(clock, 500) on the
//      cycle counter, the console's divisor and a line printed at the rate
//   d  a refused round: a user that cannot follow, then one that stays busy
//      past the deadline - nothing moved either time - then the round done
//   e  restore(): at each rate, nothing lost, nothing written; then the
//      state a Stop leaves (RM0440 6.3: SYSCLK on the HSI16, the PLL and
//      the HSE off, the range and HPRE kept) staged by hand, and restore()
//      puts the rate back
//   f  the cost: each of the thirty switches between two rates, in
//      microseconds, and whether PRIMASK was set at either end of it
//   g  the waits' bounds: the crystal's start, the PLL's lock and the
//      switch's own, each run out against a flag that never comes, timed
//      on the cycle counter against the bound stm32g4/clock.hpp derives
//   h  a crystal's fall inside a delay_us() in progress, staged by hand
//      from the tick's interrupt - SYSCLK to the HSI16, the PLL and the
//      crystal off, the failure body run through its flag's seam - from
//      170 MHz (a fall to a slower clock) and from the bare crystal's
//      8 MHz (to a faster one), the wait timed on the LSE by TIM15
//   i  a wait asked from a handler inside a switch is refused, and served
//      outside one: the handler (TIM7's vector, made pending by a clock
//      user listed after the tick) calls delay_us(20) inside commit() and
//      from main context with no switch (util/test_rate.hpp's
//      switch_refusal_letter)
//   j  A START, A ROUND AND A RESTORE() UNDER A CRYSTAL'S FAILURE: the
//      failure staged at 60 delays along each of init(), init(hz), a round
//      from the HSI16 to 170 MHz, and restore() after a Stop's state
//      (util/test_fall_walk.hpp): false, false, failed, true, and each time
//      the HSI16, the crystal and the PLL off, the record and the tick at
//      16 MHz. Then init(), and restore() after a Stop, over a failure
//      nobody has followed. init(hz) is served only before the first round,
//      so its 60 are staged once, as the program starts, and every run of
//      the letter judges those. The boot line waits for them: each lies
//      behind a crystal's start, a PLL's lock and 2 ms at rest
//   u  a baud change never waits: the console under its own line, then idle
//      (util/test_rate.hpp's console_baud_letter)
//   v  a round under the console's line waits for it (util/test_rate.hpp's
//      busy_switch_letter)
//
// NOT BENCH-VERIFIABLE HERE: the crystal's own failure - no letter stops
// the crystal, so letters h and j stage what the clock security system
// does (RM0440 7.2.9) and raise no CSSF; a real Stop - this stratum has no
// Stop site, so letters e and j stage the state a Stop leaves instead.
//
// build: boards = g474ce
// build: monitor_speed = 115200

#include <stdint.h>

#include "board.hpp"
#include "kernel/time.hpp"
#include "stm32g4/clock.hpp"
#include "stm32g4/delay.hpp"
#include "stm32g4/dwt.hpp"
#include "stm32g4/flash.hpp"
#include "stm32g4/nvic.hpp"
#include "stm32g4/platform.hpp"
#include "stm32g4/pwr.hpp"
#include "stm32g4/ticker.hpp"
#include "stm32g4/usart.hpp"
#include "util/power.hpp"
#include "util/print.hpp"
#include "util/test_fall_walk.hpp"
#include "util/test_rate.hpp"
#include "util/test_wait.hpp"
#include "util/testbench.hpp"

#include "rate_bounds.hpp"

namespace {

using namespace brio;

constexpr UartPins console_pins{.tx = board::console_tx, .rx = board::console_rx};
using Serial = Uart<board::console_usart, console_pins>;
constexpr Serial serial;

/// A user the letters steer: its prepare() answers what `answer` says
/// (letter d), and it stamps the cycle counter at its prepare() and at its
/// commit() (letter f). Listed last, its prepare() is the last before the
/// switch's sequence and its commit() the last after it: the span holds
/// the sequence and the other users' commit()s.
struct Gate {
    static inline ClockReady answer = ClockReady::ready;
    static inline uint32_t prepared = 0;
    static inline uint32_t committed = 0;
    static constexpr bool serves(uint32_t) { return true; }
    static inline bool masked = false;
    static ClockReady prepare(uint32_t) {
        prepared = CycleCounter::now();
        masked = __get_PRIMASK() != 0u;
        return answer;
    }
    static void commit(uint32_t) {
        committed = CycleCounter::now();
        masked = masked || __get_PRIMASK() != 0u;
    }
};

/// Letter i's handler pended: TIM7's vector, no timer behind it (nothing
/// here starts TIM7), pending until the core takes it - which, with
/// interrupts enabled, is before set_pending_now() returns.
struct PendTim7 {
    static void pend() { Nvic::set_pending_now(TIM7_DAC_IRQn); }
};
/// Letter i's probe, listed after the tick: its handler runs inside
/// commit() once the tick has restarted at the new rate.
using WaitCheck = WaitProbe<PendTim7>;

/// Letter j's timer: TIM2, 32 bits, undivided, on HCLK at every rate of
/// this stratum (APB1 at 1). Its registers are written here: the stratum has
/// no timer driver.
struct FallTimer {
    static void init() {
        Rcc::apb1r1_clock(RCC_APB1ENR1_TIM2EN, true);
        Rcc::apb1r1_reset(RCC_APB1RSTR1_TIM2RST);
        TIM2->ARR = 0xFFFF'FFFFu;
        TIM2->CR1 = TIM_CR1_CEN;
        Nvic::enable(TIM2_IRQn);
    }
    static uint32_t count() { return TIM2->CNT; }
    /// Counts from the timer's read to the compare in force, from this
    /// function's release listing, PCLK1 being HCLK: the read's last cycle,
    /// the add, the store, its two cycles on the bus and the bridge's one or
    /// two: 7. 16, the first lead 10 above it.
    static constexpr uint32_t arming = 16u;
    static void arm_after(uint32_t counts) {
        InterruptGuard g;
        TIM2->SR = ~TIM_SR_CC1IF;
        TIM2->CCR1 = TIM2->CNT + counts;
        TIM2->DIER = TIM_DIER_CC1IE;
    }
    static void disarm() {
        TIM2->DIER = 0u;
        TIM2->SR = ~TIM_SR_CC1IF;
    }
};
using Stamp = PrepareStamp<FallTimer>;

// ---- the clock ------------------------------------------------------------------------

constexpr uint32_t hse = board::hse_hz;
using Top = Clock<ClockSource::pll_hse, 170'000'000, PowerRegime::range1_boost, hse>;
using Mid = Clock<ClockSource::pll_hse, 150'000'000, PowerRegime::range1, hse>;
using Boost64 = Clock<ClockSource::pll_hse, 64'000'000, PowerRegime::range1_boost, hse>;
using Low = Clock<ClockSource::pll_hse, 26'000'000, PowerRegime::range2, hse>;
using Bare = Clock<ClockSource::hse, hse, PowerRegime::range2, hse>;
using Hsi = Clock<ClockSource::hsi, 16'000'000>;
using SysClock = DynamicClock<Rates<Top, Mid, Boost64, Low, Bare, Hsi>, Ticker, Serial, Gate, WaitCheck, Stamp>;
constexpr SysClock clock;
constexpr uint8_t top_index = SysClock::index_of<Top>();
constexpr uint8_t hsi_index = SysClock::index_of<Hsi>();
static_assert(SysClock::fallback_index() == hsi_index);
/// Each rate's PLL ratio, in the pack's order ({} where the rate does not
/// run the PLL).
constexpr PllConfig plls[SysClock::rate_count] = {Top::pll, Mid::pll, Boost64::pll, Low::pll, Bare::pll, Hsi::pll};

using P = Managed<Stm32g4Platform<>, SysClock>;
using Round = RateRound<P>;

TestBench<Serial> bench;

/// The ruler of the suite's time-outs: the cycle counter at the TOP rate.
/// At a lower rate a budget lasts longer in wall time - harmless for a
/// time-out; no span is measured on it.
struct Ruler {
    static uint32_t now() { return CycleCounter::now(); }
    static constexpr uint32_t hz() { return Top::hz; }
};
static_assert(CycleRuler<Ruler>);

bool lse_up = false;

/// The LSE crystal ready, waited for once and bounded: DS12288 table 42's
/// tSU(LSE) is 2 s typical, the bound 3 s. Every letter that counts against
/// the LSE asks first, and the first to ask pays the wait; false is a
/// failed verdict, and the letter stops there.
bool need_lse() {
    if (!lse_up) {
        lse_up = wait_until<Ruler>([] { return Rcc::lse_ready(); }, 3'000'000u);
    }
    if (!lse_up) {
        bench.verdict("the LSE crystal ready within 3 s of boot (tSU(LSE) 2 s typical, DS12288 table 42)", false);
    }
    return lse_up;
}

void console_drain() { (void)brio::console_drain<Ruler, Serial>(); }

uint32_t udiff(uint32_t a, uint32_t b) { return a > b ? a - b : b - a; }

/// What rate i of the pack leaves in the silicon, read back against the
/// pack's own figures.
bool registers_of(uint8_t i) {
    const bool pll = SysClock::rate_source(i) == SysclkSource::pll;
    const PllConfig c = Rcc::pll_config();
    const bool ratio = !pll || (c.m == plls[i].m && c.n == plls[i].n && c.r == plls[i].r &&
                                Rcc::pll_source() == (SysClock::rate_from_crystal(i) ? 3u : 2u));
    return Rcc::sysclk_status() == SysClock::rate_source(i) && Pwr::regime() == SysClock::rate_regime(i) &&
           FlashWaitStates::get() == SysClock::rate_wait_states(i) && (RCC->CFGR & RCC_CFGR_HPRE) == 0u &&
           Rcc::pll_ready() == pll && ratio && Rcc::hse_ready() == SysClock::rate_from_crystal(i) &&
           Rcc::hsi_ready();
}

void print_registers(uint8_t i) {
    print(serial, "  rate ", static_cast<uint32_t>(i), " (", SysClock::rate_hz(i), " Hz): SWS ",
          static_cast<uint32_t>(Rcc::sysclk_status()), " range ", static_cast<uint32_t>(Pwr::regime()), " WS ",
          static_cast<uint32_t>(FlashWaitStates::get()), " CFGR ", hex(static_cast<uint32_t>(RCC->CFGR)), " RCC_CR ",
          hex(static_cast<uint32_t>(RCC->CR)), " PLLCFGR ", hex(static_cast<uint32_t>(RCC->PLLCFGR)));
}

// =============================================================================
// a - the ladder
// =============================================================================
// THE BOUNDS are rate_bounds.hpp's, derived there once for every suite that
// counts a rate against the LSE: 61 ppm either side for a rate on the
// crystal, -11332 .. +7641 ppm for the HSI16's.

void ta_ladder() {
    if (!need_lse()) {
        return;
    }
    constexpr uint8_t order[] = {0, 1, 2, 3, 4, 5, 4, 3, 2, 1, 0};
    bool all_done = true;
    bool all_registers = true;
    bool all_rates = true;
    for (uint8_t i : order) {
        console_drain();
        const bool done = Round::set_index(i) == RateChange::done && SysClock::rate_index() == i &&
                          SysClock::hz() == SysClock::rate_hz(i);
        const bool regs = registers_of(i);
        const uint32_t cycles = LseRuler::cycles_over<rate_bounds::lse_periods>();
        // The count masked interrupts for 250 ms: the kernel's time put back.
        Ticker::advance(rate_bounds::lse_periods * 1000u / board::lse_hz);
        const uint32_t hz =
            static_cast<uint32_t>(static_cast<uint64_t>(cycles) * board::lse_hz / rate_bounds::lse_periods);
        const rate_bounds::Offset o = rate_bounds::offset(hz, SysClock::rate_hz(i));
        const bool in = cycles != 0u && rate_bounds::inside(o, SysClock::rate_from_crystal(i));
        print_registers(i);
        print(serial, "; ", done ? "done" : "NOT DONE", ", measured ", hz, " Hz, ", o.fast ? "+" : "-", o.ppm, " ppm",
              in ? "" : " OUT OF BOUNDS", crlf);
        all_done = all_done && done;
        all_registers = all_registers && regs;
        all_rates = all_rates && in;
    }
    bench.verdict("every round of the ladder done, at the rate asked", all_done);
    bench.verdict("at every rate: SWS, the range, the wait states (table 9's, the HSI16's floor of 1 kept in range "
                  "2), HPRE /1, the PLL's ratio and root where it runs and off where not, the HSE on only where "
                  "used, the HSI16 on",
                  all_registers);
    bench.verdict("every rate measured against the LSE inside its derived bound (61 ppm crystal, -11332 .. +7641 "
                  "HSI16)",
                  all_rates);
}

// =============================================================================
// b - every move between two rates
// =============================================================================
void tb_transitions() {
    uint8_t done = 0;
    uint8_t asked = 0;
    bool all_registers = true;
    for (uint8_t a = 0; a < SysClock::rate_count; ++a) {
        for (uint8_t b = 0; b < SysClock::rate_count; ++b) {
            if (a == b) {
                continue;
            }
            console_drain();
            const bool there = Round::set_index(a) == RateChange::done && registers_of(a);
            const bool moved = Round::set_index(b) == RateChange::done;
            const bool regs = registers_of(b);
            ++asked;
            done = static_cast<uint8_t>(done + (there && moved ? 1u : 0u));
            all_registers = all_registers && regs;
            if (!(there && moved && regs)) {
                print(serial, "  ", SysClock::rate_hz(a), " -> ", SysClock::rate_hz(b), " Hz: ",
                      there ? "" : "FROM NOT REACHED ", moved ? "" : "NOT DONE ", regs ? "" : "REGISTERS WRONG", crlf);
            }
        }
    }
    (void)Round::set_index(top_index);
    print(serial, "  ", done, " of ", asked, " moves done; among them boost <-> normal (170 <-> 150, 64 <-> 150), "
          "boost <-> range 2 (170, 64 <-> 26, 8) and normal <-> range 2 (150, 16 <-> 26, 8)", crlf);
    bench.verdict("all thirty moves between two rates done, both ways", done == asked && asked == 30u);
    bench.verdict("after each, the registers of the rate reached", all_registers);
}

// =============================================================================
// c - the users at each rate
// =============================================================================
//
// THE BOUNDS, DERIVED.
//  - The tick: its reload, SYST_RVR, is hz / 1000 - 1 at the rate (the
//    ticker's commit()). Its period against the cycle counter: 100 ticks
//    from one tick's edge to the hundredth, each edge seen by a poll of
//    Ticker::ticks(); the hardware's 100 x hz / 1000 cycles exactly, each end
//    late by the handler's entry, body and exit and up to one poll turn. The
//    handler's part is the same at both ends; what differs is at most one
//    poll turn and the body's own spread, each under 40 and 64 cycles (the
//    bound test_stm32g4_platform's letter c derives the same way): 2 x (40
//    + 64) = 208, under 256.
//  - delay_us(clock, 500), masked, on the cycle counter at the rate, its
//    answer true (500 us is under one SysTick period at every rate, 4000 of
//    the 8 MHz rate's 8000 cycles): at least 500 x hz / 1 MHz cycles
//    (cortexm/delay.hpp: every conversion error lands late, and the rates
//    are whole megahertz), at most that and its overshoot. The code is
//    warmed by one call first, so the timed one fetches from the cache.
//    THE OVERSHOOT, from the release listing (test_stm32g4_clock.lst): from
//    the first cycle-counter read to the wait's first SysTick VAL read, 31
//    instructions (the call, the entry's push, the refusal tests, the
//    snapshot of the count, the two flags, the index, LOAD and the count
//    again, the rate table's lookup, the cap); one turn of the loop past
//    the deadline, 14; from the last VAL read to the second cycle-counter
//    read, 11 (the turn's tail, the exit's pop with the pc): 56. Each
//    costs at most 4 cycles from the warm caches (a load, a taken branch
//    refilling the pipeline), but the push of seven registers 8 and the
//    pop of six with the pc 12 (the Cortex-M4's LDM/STM timing):
//    54 x 4 + 8 + 12 = 236, rounded up to 250.
//  - The console: its divisor, USART2_BRR, is the one usart_brr() solves
//    for 115200 baud at the rate (the console's commit()), read back as the
//    rate the line has - exact, no bound; and a line printed at the rate,
//    read by the judge.
constexpr uint32_t tick_count = 100u;
constexpr uint32_t tick_bound_cycles = 256u;   // 2 x (40 + 64) = 208, rounded up
constexpr uint32_t delay_us_asked = 500u;
constexpr uint32_t delay_overshoot_cycles = 250u;   // 54 x 4 + 8 + 12 = 236, rounded up

struct UsersAt {
    bool done = false;
    bool reload = false;
    uint32_t tick_cycles = 0;
    uint32_t delay_cycles = 0;
    bool delay_served = false;
    uint32_t baud = 0;
    uint32_t baud_want = 0;
};

UsersAt users_at(uint8_t i) {
    UsersAt u{};
    console_drain();
    u.done = Round::set_index(i) == RateChange::done;
    const uint32_t hz = SysClock::hz();
    // The tick: the reload, then 100 periods against the cycle counter.
    u.reload = SysTick->LOAD == hz / 1000u - 1u;
    const uint32_t t0 = Ticker::ticks();
    (void)wait_until<Ruler>([&] { return Ticker::ticks() != t0; }, 5'000u);
    const uint32_t c0 = CycleCounter::now();
    const uint32_t s = Ticker::ticks();
    (void)wait_until<Ruler>([&] { return Ticker::ticks() - s >= tick_count; }, 2'000'000u);
    u.tick_cycles = CycleCounter::now() - c0;
    // delay_us(), masked, warmed by one call.
    {
        InterruptGuard g;
        const bool warm = delay_us(clock, delay_us_asked);
        const uint32_t d0 = CycleCounter::now();
        const bool served = delay_us(clock, delay_us_asked);
        u.delay_cycles = CycleCounter::now() - d0;
        u.delay_served = warm && served;
    }
    // The console: the divisor the rate asks.
    u.baud = Serial::actual_baud(clock);
    u.baud_want = usart_actual_baud(hz, usart_brr(hz, 115200u).value_or(0u));
    const uint32_t floor = delay_us_asked * (hz / 1'000'000u);
    print(serial, "  at ", hz, " Hz, printed at that rate: reload ", static_cast<uint32_t>(SysTick->LOAD), ", ",
          tick_count, " ticks in ", u.tick_cycles, " cycles (", tick_count * (hz / 1000u), " +- ", tick_bound_cycles,
          "), delay_us(500) ", u.delay_served ? "served, " : "REFUSED, ", u.delay_cycles, " cycles (", floor, " to ",
          floor + delay_overshoot_cycles, "), the line at ", u.baud, " baud (", u.baud_want, ")", crlf);
    return u;
}

void tc_users() {
    bool all_done = true;
    bool ticks_ok = true;
    bool delay_ok = true;
    bool console_ok = true;
    for (uint8_t i = 0; i < SysClock::rate_count; ++i) {
        const UsersAt u = users_at(i);
        const uint32_t hz = SysClock::rate_hz(i);
        const uint32_t floor = delay_us_asked * (hz / 1'000'000u);
        all_done = all_done && u.done;
        ticks_ok = ticks_ok && u.reload && udiff(u.tick_cycles, tick_count * (hz / 1000u)) <= tick_bound_cycles;
        delay_ok = delay_ok && u.delay_served && u.delay_cycles >= floor &&
                   u.delay_cycles <= floor + delay_overshoot_cycles;
        console_ok = console_ok && u.baud != 0u && u.baud == u.baud_want;
    }
    console_drain();
    (void)Round::set_index(top_index);
    bench.verdict("every round done", all_done);
    bench.verdict("the tick at every rate: its reload hz / 1000 - 1, 100 periods within 256 cycles of 100 x hz / 1000",
                  ticks_ok);
    bench.verdict("delay_us(clock, 500) at every rate: served, at least 500 us, at most its overshoot more", delay_ok);
    bench.verdict("the console at every rate: the divisor the rate asks for 115200 baud", console_ok);
}

// =============================================================================
// d - a refused round
// =============================================================================

/// The registers a switch writes, as they stand.
struct Snapshot {
    uint32_t cr;
    uint32_t cfgr;
    uint32_t pllcfgr;
    uint32_t acr;
    uint32_t pwr_cr1;
    uint32_t pwr_cr5;
    uint8_t index;
    static Snapshot now() {
        return {RCC->CR, RCC->CFGR, RCC->PLLCFGR, FLASH->ACR, PWR->CR1, PWR->CR5, SysClock::rate_index()};
    }
    bool operator==(const Snapshot&) const = default;
};

void td_refused() {
    console_drain();
    (void)Round::set_index(top_index);
    const uint8_t to = SysClock::index_of<Low>();
    Gate::answer = ClockReady::cannot;
    const Snapshot s0 = Snapshot::now();
    const RateChange r1 = Round::set_index(to);
    const Snapshot s1 = Snapshot::now();
    Gate::answer = ClockReady::busy;
    const RateChange r2 = Round::set_index(to);
    const Snapshot s2 = Snapshot::now();
    Gate::answer = ClockReady::ready;
    const RateChange r3 = Round::set_index(to);
    const bool moved = SysClock::rate_index() == to && registers_of(to);
    console_drain();
    (void)Round::set_index(top_index);
    bench.verdict("a user that cannot follow: the round refused, RCC_CR, CFGR, PLLCFGR, FLASH_ACR, PWR_CR1 and CR5 "
                  "untouched",
                  r1 == RateChange::refused && s1 == s0);
    bench.verdict("a user busy past the deadline: the round busy, nothing moved", r2 == RateChange::busy && s2 == s0);
    bench.verdict("the user ready: the round done, at the rate asked", r3 == RateChange::done && moved);
}

// =============================================================================
// e - restore()
// =============================================================================

/// The state a Stop 0 or 1 leaves (RM0440 6.3: the PLL and the HSE
/// stopped, SYSCLK on the HSI16, the range and HPRE kept), staged with
/// Rcc's verbs: a switch off the PLL or the HSE through AHB /2 held at
/// least 1 us (7.2.7), as the silicon's own wake does not need. False when
/// a bounded wait ran out.
bool stage_stop_exit() {
    if (Rcc::sysclk_status() != SysclkSource::hsi) {
        if (!Rcc::ahb_half(true)) {
            return false;
        }
        Rcc::sysclk_select(SysclkSource::hsi);
        if (!Rcc::sysclk_wait<170'000'000u>(SysclkSource::hsi)) {   // at the rate left, up to 170 MHz
            return false;
        }
        for (uint32_t k = 0; k < 16u; ++k) {   // 2 us at the HSI16's 8 MHz under /2, at least a cycle a turn
            asm volatile("" ::: "memory");
        }
        if (!Rcc::ahb_half(false)) {
            return false;
        }
    }
    Rcc::pll_enable(false);
    const bool pll_off = Rcc::pll_wait(false);
    Rcc::hse_enable(false, false);
    return pll_off && Rcc::sysclk_status() == SysclkSource::hsi;
}

void te_restore() {
    bool quiet = true;
    bool staged = true;
    bool back = true;
    for (uint8_t i = 0; i < SysClock::rate_count; ++i) {
        console_drain();
        const bool done = Round::set_index(i) == RateChange::done;
        const Snapshot r0 = Snapshot::now();
        const bool r1 = SysClock::restore();
        const Snapshot after_quiet = Snapshot::now();
        quiet = quiet && done && r1 && after_quiet == r0;
        bool st = false;
        bool rs = false;
        uint32_t woke = 0;
        {
            InterruptGuard g;   // the tick and the console must not run on the staged HSI16
            st = stage_stop_exit();
            woke = RCC->CR;
            rs = SysClock::restore();
        }
        const bool regs = registers_of(i) && SysClock::rate_index() == i;
        print(serial, "  rate ", static_cast<uint32_t>(i), ": restore() with nothing lost ",
              after_quiet == r0 ? "wrote nothing" : "WROTE", "; RCC_CR staged ", hex(woke), ", after restore() ",
              hex(static_cast<uint32_t>(RCC->CR)), regs ? "" : " NOT BACK", crlf);
        staged = staged && st;
        back = back && rs && regs;
    }
    console_drain();
    (void)Round::set_index(top_index);
    bench.verdict("restore() at every rate, nothing lost: true, RCC_CR, CFGR, PLLCFGR, FLASH_ACR, PWR_CR1 and CR5 as "
                  "they were",
                  quiet);
    bench.verdict("the state a Stop leaves staged at every rate: SYSCLK on the HSI16, the PLL off", staged);
    bench.verdict("restore() puts each rate back: true, the rate's registers, the mirror on the rate", back);
}

// =============================================================================
// f - the cost of a switch
// =============================================================================
//
// Printed, not judged against a figure: the switch's span is the Gate's two
// stamps, its prepare() (the last before the sequence) to its commit() (the
// last after it, so the users' commit()s are in), in core cycles. HCLK moves
// inside the span, but every wait of a sequence runs on the HSI16 at
// 16 MHz (8 under the AHB's /2 for the 1 us holds); the cycles at the two
// rates themselves - the return's tests before the switch to the HSI16,
// the latency's last write and the users' commits after the switch to the
// rate - are a few hundred, so the span read at 16 MHz is its time within
// about 20 us (300 cycles at 8 MHz instead of 16: 19 us). The extremes are
// printed beside it. The masked part: the sequence holds no cpsid and no
// PRIMASK write in the release listing; the Gate samples PRIMASK at both
// ends, judged clear. Each switch is judged done.
uint32_t us_down(uint32_t cycles, uint32_t hz) { return cycles / (hz / 1'000'000u); }
uint32_t us_up(uint32_t cycles, uint32_t hz) { return (cycles + hz / 1'000'000u - 1u) / (hz / 1'000'000u); }

void tf_cost() {
    struct Span {
        uint8_t from;
        uint8_t to;
        uint32_t cycles;
        bool done;
        bool masked;
    };
    Span spans[30];
    uint8_t n = 0;
    for (uint8_t a = 0; a < SysClock::rate_count; ++a) {
        for (uint8_t b = 0; b < SysClock::rate_count; ++b) {
            if (a == b) {
                continue;
            }
            console_drain();
            const bool there = Round::set_index(a) == RateChange::done;
            console_drain();
            const bool done = Round::set_index(b) == RateChange::done;
            spans[n++] = {a, b, Gate::committed - Gate::prepared, there && done, Gate::masked};
        }
    }
    console_drain();
    (void)Round::set_index(top_index);
    bool all = true;
    bool unmasked = true;
    for (uint8_t k = 0; k < n; ++k) {
        const uint32_t f0 = SysClock::rate_hz(spans[k].from);
        const uint32_t f1 = SysClock::rate_hz(spans[k].to);
        const uint32_t lo = f0 < f1 ? f0 : f1;
        const uint32_t hi = f0 < f1 ? f1 : f0;
        print(serial, "  ", f0 / 1'000'000u, " -> ", f1 / 1'000'000u, " MHz: ", spans[k].cycles, " cycles, ",
              us_down(spans[k].cycles, hsi_hz), " us at 16 MHz (", us_down(spans[k].cycles, hi), " to ",
              us_up(spans[k].cycles, lo < 8'000'000u ? lo : 8'000'000u), " us at the extremes)",
              spans[k].done ? "" : " NOT DONE", spans[k].masked ? " MASKED" : "", crlf);
        all = all && spans[k].done;
        unmasked = unmasked && !spans[k].masked;
    }
    bench.verdict("all thirty switches done", all && n == 30u);
    bench.verdict("PRIMASK clear at every switch's two ends (the sequence masks nothing)", unmasked);
}

// =============================================================================
// g - the waits' bounds
// =============================================================================
//
// At the HSI16's rate (16 MHz, range 1, 0 wait states, the HSE and the PLL
// off), each wait is run against a flag that never comes - HSERDY with the
// HSE off, PLLRDY with the PLL off, SWS at the PLL with SW at the HSI16 -
// masked, timed on the cycle counter. stm32g4/clock.hpp's polls are
// ready_polls(us, 16 MHz, 13) (the fewest cycles a poll takes, 13; the
// most, 20, sysclk_wait()'s 22): so each wait lasts at least its time and
// at most polls x the most per poll, plus the call and the return (40
// cycles: the bl, the push and pop of the wrapper and of wait(), the
// argument loads - read in the release listing, 4 cycles an instruction).
// The bounds, in cycles at 16 MHz:
//  - the crystal: 20 ms -> 24616 polls: 320,008 .. 492,320 + 40;
//  - the PLL's lock: 80 us -> 99 polls: 1287 .. 1980 + 40;
//  - the switch: 10 us -> 13 polls: 169 .. 286 + 40.
// The masked span loses kernel ticks (the crystal's, 20 to 31 ms): put back
// by Ticker::advance() from the cycles counted. Then the silicon's own
// times inside a switch are run for real and timed, masked, each printed
// beside the data sheet's figure and judged inside the wait's bound: the
// crystal's start (HSEON to HSERDY; tSU(HSE), 2 ms typical, no maximum,
// DS12288 table 41), the PLL's lock at the 170 MHz rate's ratio from it
// (PLLON to PLLRDY; tLOCK 15 us typical, 40 at most, table 46) and its
// stop (PLLON cleared to PLLRDY low; not timed by RM0440), and VOSF out of
// range 2 (tVOST 20 us typical, 40 at most, table 37), the latency raised
// to the HSI16's 1 wait state in range 2 first (table 9) and put back
// after. Each time carries the poll's own granularity, 14 cycles, and the
// call (40): under 4 us at 16 MHz. These are the figures letter f's
// switches are read against (docs/stm32g4/clock.md, "What a switch
// costs").
struct WaitBound {
    uint32_t polls;
    uint32_t min_cycles;
    uint32_t max_cycles;
};
constexpr WaitBound bound_of(uint32_t us, uint32_t min_per_poll, uint32_t max_per_poll) {
    const uint32_t polls = ready_polls(us, hsi_hz, min_per_poll);
    return {polls, polls * min_per_poll, polls * max_per_poll + 40u};
}
constexpr WaitBound hse_bound = bound_of(Rcc::hse_start_us, Rcc::poll_cycles, Rcc::poll_cycles_max);
constexpr WaitBound pll_bound = bound_of(Rcc::pll_lock_us, Rcc::poll_cycles, Rcc::poll_cycles_max);
constexpr WaitBound sw_bound = bound_of(Rcc::switch_us, Rcc::switch_poll_cycles, Rcc::switch_poll_cycles_max);
static_assert(hse_bound.polls == 24'616u && pll_bound.polls == 99u && sw_bound.polls == 13u,
              "the figures written above");

template <typename F>
uint32_t time_masked(F f, bool& answer) {
    InterruptGuard g;
    const uint32_t c0 = CycleCounter::now();
    answer = f();
    return CycleCounter::now() - c0;
}

bool judge_wait(const char* name, const WaitBound& b, uint32_t cycles, bool answer) {
    const bool in = !answer && cycles >= b.min_cycles && cycles <= b.max_cycles;
    print(serial, "  ", name, ": ", answer ? "TRUE" : "false", " after ", cycles, " cycles, ", cycles / 16u,
          " us (", b.min_cycles, " .. ", b.max_cycles, "), ", cycles / b.polls, " cycles a poll", crlf);
    return in;
}

void tg_wait_bounds() {
    console_drain();
    const bool at_hsi = Round::set_index(hsi_index) == RateChange::done && registers_of(hsi_index);
    bool a1 = true;
    bool a2 = true;
    bool a3 = true;
    const uint32_t c1 = time_masked([] { return Rcc::hse_wait_ready(); }, a1);
    Ticker::advance(c1 / (hsi_hz / 1000u));
    const uint32_t c2 = time_masked([] { return Rcc::pll_wait(true); }, a2);
    const uint32_t c3 = time_masked([] { return Rcc::sysclk_wait(SysclkSource::pll); }, a3);
    const bool still = registers_of(hsi_index);
    bool started = false;
    const uint32_t c4 = time_masked(
        [] {
            Rcc::hse_enable(true, false);
            return Rcc::hse_wait_ready();
        },
        started);
    bool locked = false;
    Rcc::pll_configure(Top::pll, true);
    const uint32_t c5 = time_masked(
        [] {
            Rcc::pll_enable(true);
            return Rcc::pll_wait(true);
        },
        locked);
    bool unlocked = false;
    const uint32_t c6 = time_masked(
        [] {
            Rcc::pll_enable(false);
            return Rcc::pll_wait(false);
        },
        unlocked);
    Rcc::hse_enable(false, false);
    const bool stopped = Rcc::wait(RCC->CR, RCC_CR_HSERDY, false, Rcc::readback_polls);
    bool vos_ok = FlashWaitStates::set(1u) && Pwr::range(PowerRegime::range2);
    bool vos_done = false;
    const uint32_t c7 = time_masked([] { return Pwr::range(PowerRegime::range1); }, vos_done);
    vos_ok = vos_ok && vos_done && FlashWaitStates::set(0u) && registers_of(hsi_index);
    const bool j1 = judge_wait("the crystal's start (HSE off)", hse_bound, c1, a1);
    const bool j2 = judge_wait("the PLL's lock (PLL off)", pll_bound, c2, a2);
    const bool j3 = judge_wait("the switch (SW at the HSI16)", sw_bound, c3, a3);
    print(serial, "  the crystal's start (HSEON to HSERDY): ", started ? "ready" : "NOT READY", " after ", c4,
          " cycles, ", c4 / 16u, " us (tSU(HSE) 2 ms typical; the bound ", hse_bound.min_cycles / 16u, " us)", crlf);
    print(serial, "  the PLL's lock at 170 MHz's ratio (PLLON to PLLRDY): ", locked ? "locked" : "NOT LOCKED", " after ",
          c5, " cycles, ", c5 / 16u, " us (tLOCK 15 typical, 40 at most)", crlf);
    print(serial, "  the PLL's stop (PLLON cleared to PLLRDY low): ", unlocked ? "stopped" : "NOT STOPPED", " after ", c6,
          " cycles, ", c6 / 16u, " us", crlf);
    print(serial, "  VOSF out of range 2 (VOS to range 1, to VOSF low): ", vos_done ? "done" : "NOT DONE", " after ", c7,
          " cycles, ", c7 / 16u, " us (tVOST 20 typical, 40 at most)", crlf);
    console_drain();
    (void)Round::set_index(top_index);
    bench.verdict("at the HSI16's rate, the HSE and the PLL off", at_hsi && still);
    bench.verdict("the crystal starts inside the derived bound, and stops", started && c4 < hse_bound.min_cycles &&
                                                                             stopped);
    bench.verdict("the PLL locks and stops, each inside the derived bound (80 us)",
                  locked && unlocked && c5 < pll_bound.min_cycles && c6 < pll_bound.min_cycles);
    bench.verdict("VOSF falls inside the derived bound (80 us), the HSI16's state put back", vos_ok &&
                  c7 < Pwr::vos_us * 16u);
    bench.verdict("the crystal's wait answers false within 20 ms .. 30.8 ms (20 ms, 24616 polls of 13 .. 20 cycles)",
                  j1);
    bench.verdict("the PLL's wait answers false within 80 .. 126 us (80 us, 99 polls of 13 .. 20 cycles)", j2);
    bench.verdict("the switch's wait answers false within 10.6 .. 20.4 us (10 us, 13 polls of 13 .. 22 cycles)", j3);
}

// =============================================================================
// h - a crystal's fall inside a delay_us() in progress
// =============================================================================
//
// No letter can stop the crystal, so the fall is staged by hand from an
// interrupt that lands inside a delay_us(clock, 500) of main context: the
// tick's own, at the first SysTick wrap after the wait began. Its handler
// does to the chip what the clock security system does (RM0440 7.2.9:
// SYSCLK to the HSI16, the PLL and the HSE off, the range, HPRE and the
// latency kept) - by stage_stop_exit(), letter e's sequence, which ends in
// that state - and runs the failure body whole through its flag's seam
// (SysClock::failure_isr<StagedCss>(), a flag that stands and a clear that
// clears nothing). The body records the fall and restarts the tick at
// 16 MHz: a new SysTick LOAD and VAL cleared, under the wait. The wait must
// see it (cortexm/delay.hpp: the clock's rate_changes() moved) and start
// again in full at the HSI16's 16 cycles a microsecond.
//
// Two falls: from 170 MHz (to a clock ten times slower) and from the bare
// crystal's 8 MHz (to one twice FASTER). The wait starts when SysTick's
// VAL is 100 to 200 us before the wrap, so the handler lands that far in.
//
// THE RULER is the LSE through TIM15 (stm32g4/clock.hpp's LseCounter), in
// periods of P = 1 / 32768 s = 30.518 us, which no change of HCLK moves:
// four reads - t0 before the call, h0 and h1 at the handler's entry and
// exit, t1 after the return. A span of n periods between two reads is a
// time T with (n - 1) P < T < (n + 1) P (each read falls anywhere inside
// its period); the crystal's own tens of ppm are under a thousandth of a
// period over these spans.
//
// THE BOUNDS, DERIVED.
//  - The whole wait, t0 to t1, AT LEAST the 500 us asked: a wait of
//    T >= 500 us reads n > 500 / 30.518 - 1 = 15.4 periods, so n >= 16.
//    The repaired wait lasts the 100 to 200 us before the fall, the
//    handler, and 8000 HSI16 cycles after it - at least
//    8000 / (16 MHz x 1.007641) = 496.2 us at the HSI16's fastest
//    (rate_bounds.hpp's +7641 ppm) - so T > 596 us. The wait of the tree
//    before the repair read the cleared VAL as a period gone by and
//    answered at its next poll: T = 100 to 200 us and the handler (some
//    tens of us), under 300 us: n < 300 / 30.518 + 1 = 10.8, at most 10
//    - the verdict fails it.
//  - The wait after the fall alone, h1 to t1, started again IN FULL: the
//    8000 cycles, 496.2 us at the HSI16's fastest and 505.7 us at its
//    slowest (-11332 ppm: 15.82 MHz), and around them what the release
//    listing runs outside the counted cycles, counted there: the
//    handler's tail after h1 (strh, pop), the interrupted turn's rest (at
//    most 17 instructions, landing just after the turn's count read: the
//    turn's tail, the next turn's VAL and count reads and the branch out),
//    the restart (7), the last turn past the deadline (14), the loop's
//    exit and the return (11, the ldmia among them) and the caller's 5 up
//    to the read of t1: 56 instructions. Each costs at most 4 cycles (a
//    taken branch, Cortex-M4 TRM 3.3.1) but the two multiple loads, 8 and
//    12 (the ldmia of six registers and the pc); the exception's return,
//    30 at most (an extended frame's 26 words unstacked); and every cache
//    line on the path filled anew, 6 lines of 4 x 64 bits at the 4 wait
//    states the 170 MHz rate left in force (RM0440 3.3.3), 20 cycles each,
//    120. That is 54 x 4 + 8 + 12 + 30 + 120 = 386 cycles, 24.4 us at
//    15.82 MHz: 496.2 .. 530.1 us. So n > 496.2 / 30.518 - 1 = 15.3 and
//    n < 530.1 / 30.518 + 1 = 18.4: 16 to 18 periods. The ceiling's
//    margin: 19 needs T > 18 x 30.518 = 549.3 us, 19.2 us (304 cycles at
//    15.82 MHz) past the count's worst.
//    A wait that carried its progress over instead would read 12 to 15;
//    one that ended at once, 0 or 1.
//  - After the body: the clock's record the HSI16's rate (its index, 16
//    MHz, the state `failed`) and SysTick's reload 15999; then
//    follow_failure() done, and the round back to 170 MHz done.
// The span before the fall (t0 to h0) and the handler's own (h0 to h1)
// are printed, not judged.
struct StagedCss {
    static bool css_failed() { return true; }
    static void clear_css() {}
};

constexpr uint32_t fall_asked_us = 500u;
constexpr uint32_t fall_lead_us = 200u;   // the wait begins 100 to 200 us before the wrap
constexpr uint16_t fall_whole_min = 16u;   // 500 / 30.518 - 1 = 15.4
constexpr uint16_t fall_after_min = 16u;   // 496.2 / 30.518 - 1 = 15.3
constexpr uint16_t fall_after_max = 18u;   // 530.1 / 30.518 + 1 = 18.4

volatile bool fall_armed = false;
volatile bool fall_staged = false;
volatile bool fall_body = false;
volatile bool fall_in_wait = false;   // main is between its ruler's read and the call's return
volatile bool fall_inside = false;    // the handler found main there
volatile uint16_t fall_h0 = 0;
volatile uint16_t fall_h1 = 0;

/// The tick's handler, and the staged fall when a letter armed it.
void on_tick() {
    Ticker::tick();
    if (fall_armed) {
        fall_armed = false;
        fall_inside = fall_in_wait;
        fall_h0 = LseCounter::now();
        fall_staged = stage_stop_exit();
        fall_body = SysClock::failure_isr<StagedCss>();
        fall_h1 = LseCounter::now();
    }
}

struct FallRun {
    bool from_done = false;
    bool phased = false;
    bool inside = false;
    bool served = false;
    bool staged = false;
    bool body = false;
    bool record = false;
    bool followed = false;
    bool back = false;
    uint16_t before = 0;
    uint16_t handler = 0;
    uint16_t after = 0;
    uint16_t whole = 0;
};

FallRun fall_from(uint8_t from) {
    FallRun f{};
    console_drain();
    f.from_done = Round::set_index(from) == RateChange::done;
    const uint32_t lead = fall_lead_us * (SysClock::rate_hz(from) / 1'000'000u);
    fall_staged = false;
    fall_body = false;
    fall_inside = false;
    // The wait begins inside the window: VAL from 200 us to 100 us before
    // the wrap (a poll is far shorter than the window's 100 us, and the
    // ruler's read before the call far shorter than the 100 us left).
    f.phased = wait_until<Ruler>(
        [&] {
            const uint32_t v = SysTick->VAL;
            return v <= lead && v >= lead / 2u;
        },
        10'000u);
    fall_armed = true;
    const uint16_t t0 = LseCounter::now();
    fall_in_wait = true;
    f.served = delay_us(clock, fall_asked_us);
    fall_in_wait = false;
    const uint16_t t1 = LseCounter::now();
    fall_armed = false;
    f.inside = fall_inside;
    f.staged = fall_staged;
    f.body = fall_body;
    // The record the handler wrote is volatile words of the clock's, so
    // each read below is a load of the word as it stands, whatever the
    // wait before it did.
    f.record = SysClock::state() == ClockState::failed && SysClock::rate_index() == hsi_index &&
               SysClock::hz() == hsi_hz && SysTick->LOAD == hsi_hz / 1000u - 1u;
    f.before = static_cast<uint16_t>(fall_h0 - t0);
    f.handler = static_cast<uint16_t>(fall_h1 - fall_h0);
    f.after = static_cast<uint16_t>(t1 - fall_h1);
    f.whole = static_cast<uint16_t>(t1 - t0);
    f.followed = SysClock::follow_failure() == RateChange::done;
    console_drain();
    f.back = Round::set_index(top_index) == RateChange::done && registers_of(top_index);
    print(serial, "  from ", SysClock::rate_hz(from), " Hz: delay_us(", fall_asked_us, ") ",
          f.served ? "served" : "REFUSED", " in ", f.whole, " LSE periods (at least ", fall_whole_min, "): ", f.before,
          " before the fall, ", f.handler, " in the handler, ", f.after, " after it (", fall_after_min, " .. ",
          fall_after_max, ")", f.staged ? "" : ", STAGING FAILED", f.body ? "" : ", THE BODY ANSWERED FALSE",
          f.record ? "" : ", THE RECORD WRONG", f.phased ? "" : ", NOT PHASED", f.inside ? "" : ", THE FALL OUTSIDE THE WAIT", crlf);
    return f;
}

void th_fall_in_delay() {
    if (!need_lse()) {
        return;
    }
    LseCounter::start();
    const FallRun slower = fall_from(top_index);
    const FallRun faster = fall_from(SysClock::index_of<Bare>());
    LseCounter::stop();
    auto setup = [](const FallRun& f) {
        return f.from_done && f.phased && f.inside && f.staged && f.body && f.record && f.followed && f.back;
    };
    auto whole = [](const FallRun& f) { return f.served && f.whole >= fall_whole_min; };
    auto after = [](const FallRun& f) { return f.after >= fall_after_min && f.after <= fall_after_max; };
    bench.verdict("each fall staged inside the wait: the rate left reached, the wait phased, the fall inside it, SYSCLK on the HSI16 "
                  "with the PLL and the crystal off, the body true, the record the HSI16's with SysTick's reload "
                  "15999, follow_failure() done, the round back to 170 MHz done",
                  setup(slower) && setup(faster));
    bench.verdict("a fall to a slower clock (170 -> 16 MHz): the wait served, at least 500 us (16 LSE periods)",
                  whole(slower));
    bench.verdict("a fall to a FASTER clock (8 -> 16 MHz): the wait served, at least 500 us (16 LSE periods)",
                  whole(faster));
    bench.verdict("both falls: the wait after the fall alone started again in full, 496 .. 531 us (16 .. 18 LSE "
                  "periods)",
                  after(slower) && after(faster));
}

// =============================================================================
// i - a wait inside a switch
// =============================================================================
// From 170 MHz to 26 MHz (range 1 boost to range 2, the PLL relocked):
// the handler lands inside commit() after the tick's restart at 26 MHz.
void ti_switch_refusal() {
    switch_refusal_letter<Round, WaitCheck, Serial>(bench, top_index, SysClock::index_of<Low>());
}

// =============================================================================
// j - a start, a round and a restore() under a crystal's failure
// =============================================================================
//
// THE FAILURE is what RM0440 7.2.9 says it is, step by step: the HSE off
// always; SYSCLK to the HSI16 and the PLL off only where the HSE, bare or
// through the PLL, was the system clock. So one that lands while the PLL
// locks leaves PLLON set and the PLL without its input. Where the PLL was
// the system clock the hand goes through AHB /2 (7.2.7), as the silicon's
// own switch does not, and puts HPRE back as it found it. The walk, its
// leads and how many must land inside: util/test_fall_walk.hpp.
//
// THE CRYSTAL AS EACH CALL BEGINS: running for init() and init(hz), called
// from the top rate; stopped for a round and for restore(), which start it.
// There eight leads are counted from RCC_CIFR's HSERDYF, "Set by hardware when
// the HSE clock becomes stable and HSERDYIE is set" (7.4.6), and its
// interrupt, so that some land in the PLL's lock whatever the start took.
//
// HOW MANY AHEAD OF THE CRYSTAL'S START (ahead_least). From the sequence's
// first store (switching_ raised, in enter()) to the store that sets HSEON the
// release listing runs more than 120 instructions (the HSI16 asked for and
// awaited, HPRE written and read back, SW, the PLL's stop, the range read),
// each a cycle of HCLK, which the timer counts, at the least. The first lead
// lands 26 counts after the timer is read (FallTimer::arming and 10) and the
// sequence opens 15 instructions after that read at the least, so it lands at
// most 11 into the stretch and the eleventh at most 111. One of them the
// kernel tick's handler may hold past the store: 10.
//
//
// restore() is walked from the state a Stop leaves, letter e's.
//
// A FAILURE NOBODY HAS FOLLOWED, under restore(), is staged at 170 MHz, so
// the record is the HSI16's before the Stop as after it. The other case, a
// failure over a PLL on the HSI16 that 7.2.9 leaves running and a Stop then
// takes away, needs such a rate, and this pack has none.

struct Stage {
    using Clock = SysClock;
    using Ruler = ::Ruler;
    using Timer = FallTimer;
    static bool on_crystal() {
        const SysclkSource s = Rcc::sysclk_status();
        return s == SysclkSource::hse || (s == SysclkSource::pll && Rcc::pll_source() == 3u);
    }
    static bool fall() {
        bool ok = true;
        if (on_crystal()) {
            const uint32_t hpre = RCC->CFGR & RCC_CFGR_HPRE;
            ok = stage_stop_exit();
            RCC->CFGR = (RCC->CFGR & ~RCC_CFGR_HPRE) | hpre;
        }
        Rcc::hse_enable(false, false);
        return ok;
    }
    static bool parked() {
        return Rcc::sysclk_status() == SysclkSource::hsi && (RCC->CFGR & RCC_CFGR_HPRE) == 0u &&
               (RCC->CR & (RCC_CR_HSEON | RCC_CR_PLLON)) == 0u;
    }
    static uint32_t tick_hz() { return (SysTick->LOAD + 1u) * 1000u; }
    static bool crystal_on() { return (RCC->CR & RCC_CR_HSEON) != 0u; }
    static bool pll_on() { return (RCC->CR & RCC_CR_PLLON) != 0u; }
    static bool locking() {
        return (RCC->CR & (RCC_CR_HSERDY | RCC_CR_PLLON | RCC_CR_PLLRDY)) == (RCC_CR_HSERDY | RCC_CR_PLLON);
    }
    /// From the ready interrupt to PLLON the release listing has the stopped
    /// PLL's flag read and the ratio's write, under 160 counts with the
    /// interrupt's own tail, and the lock then lasts 240 counts (DS12288
    /// table 46, 15 us typical, at 16 MHz): of 8 leads out to 336, 40 apart,
    /// at least four land in it.
    static constexpr uint32_t ready_step = 40u;
    static void ready_line(bool on) {
        Nvic::disable(RCC_IRQn);
        RCC->CIER = on ? RCC->CIER | RCC_CIER_HSERDYIE : RCC->CIER & ~RCC_CIER_HSERDYIE;
        RCC->CICR = RCC_CICR_HSERDYC;
        if (on) {
            (void)RCC->CIFR;   // the clear has reached the RCC before the line's pending bit is dropped
            Nvic::clear_pending(RCC_IRQn);
            Nvic::enable(RCC_IRQn);
        }
    }
};
using Falls = FallWalk<Stage>;
constexpr uint8_t ahead_least = 10u;

/// The failures inside init(hz), in main() before the first clock round:
/// from run_begins() on init(hz) is refused, and a round begins the run.
FallWalk<Stage>::Walk at_rate{};

void walk_init_at_rate() {
    at_rate = Falls::along(false, false, false, [] { return SysClock::init(); },
                           [] { return SysClock::init<Top::hz>(); });
    // init() tells no user the rate: the console and the tick, left where
    // the last failure's follow_failure() put them, are bound again.
    at_rate.sound = SysClock::init() && Serial::init(clock, 115200) && Ticker::init(clock) && at_rate.sound;
}

// THE PLL'S FLAG AFTER ITS CRYSTAL DIED. A PLL locked on the crystal keeps
// PLLRDY for milliseconds once the crystal is gone and PLLON is cleared
// (Rcc::pll_dead_stop_us), and the walks' own failures land there only now
// and then. Staged by hand here at the HSI16's rate, twice: a round to the
// top rate over it, which starts the crystal again, and the wait a PLL rate
// on the HSI16 would make, timed. 300 us: past the 124 us that to_hsi()'s
// own wait lasts at most, so a flag up at their end outlives that wait. It
// falls sooner now and then (0.2 ms the shortest of 1,500, about one in a
// hundred under 0.3), so the stage is made again, four times at the most.
bool dead_pll_once() {
    Rcc::hse_enable(true, false);
    bool ok = Rcc::hse_wait_ready();
    Rcc::pll_configure(Top::pll, true);
    Rcc::pll_enable(true);
    ok = Rcc::pll_wait(true) && ok;
    Rcc::hse_enable(false, false);
    ok = brio::delay_us(clock, 100u) && ok;   // the crystal's ring-down
    Rcc::pll_enable(false);
    return brio::delay_us(clock, 300u) && ok && Rcc::pll_ready();
}
bool stage_dead_pll() { return dead_pll_once() || dead_pll_once() || dead_pll_once() || dead_pll_once(); }

void tj_failure_inside() {
    console_drain();
    const auto to_top = [] { return Round::set_index(top_index) == RateChange::done; };
    const auto to_hsi = [] { return Round::set_index(hsi_index) == RateChange::done; };
    // Where every round begins: the HSI, the crystal stopped as restore()
    // and a boot find it.
    const auto to_rest = [&] {
        const bool there = to_hsi();
        Rcc::hse_enable(false, false);
        return there;
    };
    const Falls::Walk whole = Falls::along(false, false, false, to_top, [] { return SysClock::init(); });
    const Falls::Walk round = Falls::along(false, true, true, to_rest, to_top);
    const Falls::Walk restored = Falls::along(true, true, false, [&] { return to_top() && stage_stop_exit(); },
                                              [] { return SysClock::restore(); });
    bool sound = to_top() && Falls::fall_now();
    const Falls::End again = Falls::standing(SysClock::init());
    sound = SysClock::follow_failure() == RateChange::done && to_top() && sound;
    sound = Falls::fall_now() && stage_stop_exit() && sound;
    const Falls::End owed = Falls::standing(SysClock::restore());
    sound = SysClock::follow_failure() == RateChange::done && to_top() && sound;

    const bool stood_round = to_rest() && stage_dead_pll();
    const bool round_over = to_top() && registers_of(top_index);
    const bool stood_wait = to_rest() && stage_dead_pll();
    const uint32_t from = CycleCounter::now();
    const bool stopped = Rcc::pll_wait_stopped(false);
    const uint32_t stop_us = (CycleCounter::now() - from) / 16u + 300u;
    sound = to_top() && sound;

    Falls::print_walk<Serial>("init()", whole);
    console_drain();
    Falls::print_walk<Serial>("init(hz)", at_rate);
    console_drain();
    Falls::print_walk<Serial>("a round's switch", round);
    console_drain();
    Falls::print_walk<Serial>("restore()", restored);
    console_drain();
    print(serial, "  a failure nobody followed, then init(): ");
    Falls::print_end<Serial>(again);
    print(serial, crlf, "  one at 170 MHz, a Stop, then restore(): ");
    Falls::print_end<Serial>(owed);
    print(serial, crlf, "  a PLL whose crystal died: its ready flag ", stood_round && stood_wait ? "stood" : "DID NOT STAND",
          " past 300 us, and fell ", stop_us, " us after PLLON was cleared", crlf);
    bench.verdict("the failures staged along the whole of each sequence, ahead of the store that starts the crystal and "
                  "behind it, each followed and the top rate taken back",
                  Falls::spanned(whole, ahead_least) && Falls::spanned(at_rate, ahead_least) &&
                      Falls::spanned(round, ahead_least) && Falls::spanned(restored, ahead_least) && sound);
    bench.verdict("a failure inside init(): false, on the HSI16, the crystal off, the record and the tick at its rate, "
                  "the state failed",
                  Falls::as_stated(whole));
    bench.verdict("the same inside init(hz)", Falls::as_stated(at_rate));
    bench.verdict("the same inside a round's switch, which answers failed", Falls::as_stated(round));
    bench.verdict("the same inside restore(), which answers true", Falls::as_stated(restored));
    bench.verdict("init() over a failure nobody has followed: false, and the same end", !again.answer && Falls::on_record(again));
    bench.verdict("restore() after a Stop, over a failure nobody has followed: true, and the same end",
                  owed.answer && Falls::on_record(owed));
    bench.verdict("a PLL whose crystal died, its ready flag standing: a round to the top rate done, its registers "
                  "reached; the stop awaited over the HSI16",
                  stood_round && round_over && stood_wait && stopped);
}

// =============================================================================
// u, v - the shared letters
// =============================================================================
void tu_baud_change() { console_baud_letter<Ruler, Serial>(bench, SysClock::hz(), 115'200u); }
void tv_busy_switch() { busy_switch_letter<Ruler, Round, Serial>(bench, top_index, hsi_index); }

void banner() {
    print(serial, crlf, "test_stm32g4_clock - the dynamic clock: the ladder, the ranges, the users, restore()", crlf);
    bench.menu();
}

}   // namespace

extern "C" void USART2_IRQHandler() { (void)Serial::isr(); }
extern "C" void SysTick_Handler() { on_tick(); }
/// TIM2's compare: letter j's failures.
extern "C" void TIM2_IRQHandler() { Falls::isr(); }
/// The crystal's ready flag: the leads counted from it.
extern "C" void RCC_IRQHandler() { Falls::ready_isr(); }
extern "C" void TIM7_DAC_IRQHandler() {
    WaitCheck::answer<SysClock>(WaitCheck::in_commit, [] { return brio::delay_us(clock, WaitCheck::wait_us); });
}

int main() {
    const bool clock_ok = SysClock::init();
    (void)brio::CycleCounter::init();
    brio::Rcc::lse_enable(brio::LseDrive::medium_high);   // awaited by the first letter that counts against it
    const bool serial_ok = Serial::init(clock, 115200);
    const bool tick_ok = brio::Ticker::init(clock);
    brio::Nvic::enable(TIM7_DAC_IRQn);
    FallTimer::init();
    brio::enable_interrupts();
    walk_init_at_rate();

    bench.letter('a', "the ladder: each rate's registers and its rate against the LSE", ta_ladder);
    bench.letter('b', "every move between two rates, both ways: each round done, the registers reached",
                 tb_transitions);
    bench.letter('c', "the users at each rate: the tick, delay_us(), the console", tc_users);
    bench.letter('d', "a refused round: a user that cannot, one that stays busy, nothing moved", td_refused);
    bench.letter('e', "restore(): nothing lost writes nothing; a Stop's state staged, the rate put back", te_restore);
    bench.letter('f', "the cost: thirty switches", tf_cost);
    bench.letter('g', "the waits' bounds: the crystal, the PLL, the switch, each run out at 16 MHz", tg_wait_bounds);
    bench.letter('h', "a crystal's fall staged inside a delay_us(): from 170 and from 8 MHz, timed on the LSE",
                 th_fall_in_delay);
    bench.letter('i', "a handler's delay_us() inside a switch refused, outside one served", ti_switch_refusal);
    bench.letter('j', "init(), init(hz), a round and restore() with a crystal's failure landing inside them",
                 tj_failure_inside);
    bench.letter('u', "a baud change never waits: the console under a line, then idle", tu_baud_change);
    bench.letter('v', "a round waits for the console's line", tv_busy_switch);

    if (serial_ok) {
        brio::print(serial, brio::crlf, "boot: clk=", clock_ok ? "170 MHz" : "FAILED", " tick=",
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
            bench.handle(static_cast<char>(c));
        }
        bench.prompt();
    }
}
