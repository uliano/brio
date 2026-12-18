// DynamicClock family smoke TU: the clock a program moves at run time. On
// every header, a pack of the HSI16 alone (the reset state, the one rate
// every part has) with the tick and a console as its users. Where RM0440
// is the part's manual (`rm0440_part`), the HSI16 in both ranges, two
// rates at one figure that only an index tells apart. On the STM32G474,
// whose data sheet the clock reads (`ds12288_part`), the bench ladder: 170
// MHz in range 1 boost, 150 in range 1 normal, 64 in range 1 boost, 26 in
// range 2, the bare 8 MHz crystal in range 2, the HSI16 - its constants,
// the HSI16's wait-state floor, the index forms, the boot's three forms,
// the failure's two verbs, restore(), and the users' clock verbs; and a
// crystal and an HSI16 rate at one figure, the crystal's the default.
#include <stdint.h>

#include "stm32g4/clock.hpp"
#include "stm32g4/delay.hpp"
#include "stm32g4/platform.hpp"
#include "stm32g4/ticker.hpp"
#include "stm32g4/usart.hpp"

using namespace brio;

constexpr UartPins pins2{.tx = {'A', 2, PinFunction::af7}, .rx = {'A', 3, PinFunction::af7}};
using Console = Uart<2, pins2>;
constexpr UartPins pins1{.tx = {'A', 9, PinFunction::af7}, .rx = {'A', 10, PinFunction::af7}};
using Fixed = Uart<1, pins1, 64, 64, NoDmaEngine, NoDmaEngine, UartOptions{.kernel_clock = UsartClock::hsi16}>;

using Hsi = Clock<ClockSource::hsi, 16'000'000>;

template <typename D, bool crystal>
void dynamic_verbs(D clock) {
    (void)D::init();
    (void)D::init(16'000'000);
    if constexpr (D::can_run_at(D::rate_hz(D::rate_count - 1u))) {   // twins: no figure names them
        (void)D::template init<D::rate_hz(D::rate_count - 1u)>();
    }
    (void)D::state();
    D::run_begins();
    (void)D::hz();
    (void)D::pclk1_hz();
    (void)D::pclk2_hz();
    (void)D::rate_index();
    (void)D::regime();
    (void)D::switching();
    (void)D::restore();
    if constexpr (crystal) {   // the failure verbs are refused where no rate runs the HSE
        (void)D::failure_isr();
        (void)D::follow_failure();
    }
    (void)clock_hz(clock);
    (void)apb_hz(clock, true);
    (void)delay_us(clock, 10);
    (void)Ticker::init(clock);
    (void)Console::init(clock, 115200);
}

// The users' clock verbs, compiled as the clock's folds call them.
template <typename U>
void user_verbs() {
    (void)U::serves(16'000'000);
    (void)U::prepare(16'000'000);
    U::commit(16'000'000);
}

// The HSI16 alone, on every header.
using Alone = DynamicClock<Rates<Hsi>, Ticker, Console>;
static_assert(!Alone::is_static && Alone::rate_count == 1 && Alone::fallback_index() == 0);
static_assert(Alone::hse_hz == 0 && clock_fastest_hz<Alone>() == 16'000'000);
static_assert(Alone::lists<Console> && Alone::lists<Ticker> && !Alone::lists<Fixed>);
// A kernel clock that does not move answers a constant; the bus clock and
// SYSCLK are the commit's to learn.
static_assert(usart_kernel_clock_hz<Alone>(UsartClock::hsi16) == 16'000'000 &&
              usart_kernel_clock_hz<Alone>(UsartClock::lse) == 32'768 &&
              usart_kernel_clock_hz<Alone>(UsartClock::pclk) == 0 &&
              usart_kernel_clock_hz<Alone>(UsartClock::sysclk) == 0);

// The HSI16 in both ranges, where RM0440 is the manual: twin rates fed
// alike, which no frequency names - the index does.
template <bool known>
void twin_hsi() {
    if constexpr (known) {
        using Hsi2 = Clock<ClockSource::hsi, 16'000'000u + (known ? 0u : 1u), PowerRegime::range2>;
        using Twins = DynamicClock<Rates<Hsi, Hsi2>, Ticker, Console>;
        static_assert(Twins::index_of(16'000'000) == Twins::rate_count && !Twins::rates_named_by_hz());
        static_assert(Twins::template index_of<Hsi2>() == 1 && Twins::rate_wait_states(1) == 1 &&
                      Twins::rate_regime(1) == PowerRegime::range2);
        dynamic_verbs<Twins, false>(Twins{});
    }
}
template void twin_hsi<rm0440_part>();

#if defined(STM32G474xx)
static_assert(ds12288_part);

// The bench ladder: the first rate the boot's.
using Top = Clock<ClockSource::pll_hse, 170'000'000, PowerRegime::range1_boost, 8'000'000>;
using Mid = Clock<ClockSource::pll_hse, 150'000'000, PowerRegime::range1, 8'000'000>;
using Boost64 = Clock<ClockSource::pll_hse, 64'000'000, PowerRegime::range1_boost, 8'000'000>;
using Low = Clock<ClockSource::pll_hse, 26'000'000, PowerRegime::range2, 8'000'000>;
using Bare = Clock<ClockSource::hse, 8'000'000, PowerRegime::range2, 8'000'000>;
using Ladder = DynamicClock<Rates<Top, Mid, Boost64, Low, Bare, Hsi>, Ticker, Console>;
constexpr Ladder ladder;
static_assert(!Ladder::is_static && Ladder::rate_count == 6);
static_assert(Ladder::rate_hz(0) == 170'000'000 && Ladder::rate_hz(4) == 8'000'000);
static_assert(Ladder::index_of(26'000'000) == 3 && Ladder::index_of<Bare>() == 4 && !Ladder::can_run_at(48'000'000));
static_assert(Ladder::rates_named_by_hz() && Ladder::fallback_index() == 5);
static_assert(Ladder::rate_from_crystal(0) && Ladder::rate_from_crystal(4) && !Ladder::rate_from_crystal(5));
static_assert(Ladder::rate_regime(0) == PowerRegime::range1_boost && Ladder::rate_regime(1) == PowerRegime::range1 &&
              Ladder::rate_regime(2) == PowerRegime::range1_boost && Ladder::rate_regime(3) == PowerRegime::range2);
static_assert(Ladder::rate_source(0) == SysclkSource::pll && Ladder::rate_source(4) == SysclkSource::hse &&
              Ladder::rate_source(5) == SysclkSource::hsi);
// One HSE across the pack: its rate and its pins.
static_assert(Ladder::hse_hz == 8'000'000 && Ladder::hse_pins == HseMode::crystal);
// Table 9's wait states, the HSI16's floor of 1 kept by the bare crystal
// in range 2 (0 in the table).
static_assert(Ladder::rate_wait_states(0) == 4 && Ladder::rate_wait_states(1) == 4 &&
              Ladder::rate_wait_states(2) == 1 && Ladder::rate_wait_states(3) == 2 &&
              Ladder::rate_wait_states(4) == 1 && Ladder::rate_wait_states(5) == 0);
static_assert(Bare::table_wait_states == 0 && Bare::wait_states == 1);
// The every-rate question, true where each rate answers true; the fastest.
static_assert(clock_every_rate<Ladder>([]<typename R>() { return R::hz >= 8'000'000; }));
static_assert(!clock_every_rate<Ladder>([]<typename R>() { return R::hz > 8'000'000; }));
static_assert(clock_every_rate<Top>([]<typename R>() { return R::hz == 170'000'000; }));
static_assert(clock_fastest_hz<Ladder>() == 170'000'000 && clock_fastest_hz<Top>() == 170'000'000);

// A crystal rate and an HSI16 rate at one figure: the crystal's is the
// default (util/clock.hpp's rate_named_by_hz), the HSI16's named by index.
using Pll16 = Clock<ClockSource::pll_hse, 16'000'000, PowerRegime::range1, 8'000'000>;
using Twin = DynamicClock<Rates<Top, Pll16, Hsi>, Ticker, Console>;
static_assert(Twin::index_of(16'000'000) == 1 && Twin::index_of<Hsi>() == 2 && Twin::rates_named_by_hz());
static_assert(Twin::fallback_index() == 2);

// A crystal above range 2's 26 MHz (RM0440 table 50, DS12288 table 39):
// the pack's range-2 rates run without it (a range-2 rate on it is
// refused, neg/clock_hse_range2_past_26_mhz.cpp), and every sequence of a
// rate that does not use it turns it off BEFORE the range moves.
using Fast = Clock<ClockSource::pll_hse, 170'000'000, PowerRegime::range1_boost, 48'000'000>;
using Hsi2 = Clock<ClockSource::hsi, 16'000'000, PowerRegime::range2>;
using FastCrystal = DynamicClock<Rates<Fast, Hsi2>, Ticker, Console>;
static_assert(FastCrystal::hse_hz == 48'000'000 && !FastCrystal::rate_from_crystal(1) &&
              FastCrystal::rate_regime(1) == PowerRegime::range2 && FastCrystal::fallback_index() == 1);

void crystal_packs() {
    dynamic_verbs<Ladder, true>(ladder);
    dynamic_verbs<Twin, true>(Twin{});
    dynamic_verbs<FastCrystal, true>(FastCrystal{});
    // The static clock's failure body: a clock fault by default.
    (void)Top::failure_isr<Stm32g4Platform<>>();
    Rcc::css_arm();
    (void)Rcc::css_failed();
    Rcc::clear_css();
    (void)Rcc::pll_source();
    (void)Rcc::pll_config();
}
#endif

void dynamic_clock() {
    dynamic_verbs<Alone, false>(Alone{});
    user_verbs<Console>();
    user_verbs<Ticker>();
    (void)Console::fail_over(16'000'000);
    // A port on the HSI16 under a static clock: its kernel does not follow
    // the core, so it is no user and no dynamic clock lists it.
    (void)Fixed::init(Hsi{}, 115200);
}
