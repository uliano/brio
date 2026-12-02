// LPTIM family smoke TU: every Lptim<n> the header declares, its verbs and
// tasks, and the tickless timebase with the platform's idle_until(), on
// every RM0481 class (the H503 and the H5Ex/H5Fx refuse by name,
// neg/lptim_manual_unread.cpp).
#include "kernel/platform.hpp"
#include "stm32h5/clock.hpp"
#include "stm32h5/lptim.hpp"
#include "stm32h5/lptim_ticker.hpp"
#include "stm32h5/platform.hpp"

using namespace brio;

static_assert(lptim_trigger_code(LptimTrigger::gpdma1_ch4_tc) == 5);
static_assert(lptim_trigger_valid(1, LptimTrigger::tamp_trg2) && !lptim_trigger_valid(2, LptimTrigger::tamp_trg2));
static_assert(lptim_trigger_valid(2, LptimTrigger::gpdma1_ch0_tc) && !lptim_trigger_valid(3, LptimTrigger::gpdma1_ch0_tc));
static_assert(lptim_capture_offset(LptimPrescaler::div1, LptimFilter::samples8) == 13);
static_assert(lptim_capture_offset(LptimPrescaler::div4, LptimFilter::samples8) == 5);
static_assert(lptim_one_shot_safe(4, 4, 3, 64'000'000u, 250'000'000u));
static_assert(!lptim_one_shot_safe(4, 4, 3, 64'000'000u, 1'000'000u));
static_assert(lptim_one_shot_safe(4, 4, 2, 64'000'000u, 1'000'000u));

// LptimPwm's compare: CCRx = top - duty, never ARR itself (48.4.10, 48.7.13),
// so a duty of 0 is one count high.
static_assert(lptim_pwm_compare(99, 25) == 74 && lptim_pwm_compare(99, 99) == 0 && lptim_pwm_compare(99, 500) == 0);
static_assert(lptim_pwm_compare(99, 0) == 98 && lptim_pwm_compare(0xFFFF, 0) == 0xFFFE);
consteval bool pwm_compare_below_arr(uint16_t top) {
    for (uint32_t d = 0; d <= top + 1u; ++d) {
        if (lptim_pwm_compare(top, static_cast<uint16_t>(d)) >= top) return false;
    }
    return true;
}
static_assert(pwm_compare_below_arr(2) && pwm_compare_below_arr(99) && pwm_compare_below_arr(1000));
static_assert(lptim_clock_runs_in_stop(LptimClock::lse) && !lptim_clock_runs_in_stop(LptimClock::pclk));

#if !defined(STM32H503xx) && !defined(STM32H5E4xx) && !defined(STM32H5E5xx) && !defined(STM32H5F4xx) && \
    !defined(STM32H5F5xx)
static_assert(Lptim<1>::exti_line == 38 && Lptim<2>::exti_line == 39 && Lptim<1>::channels == 2);
static_assert(lptim_config_valid(1, {.encoder = true}) && !lptim_config_valid(1, {.prescaler = LptimPrescaler::div2, .encoder = true}));
static_assert(!lptim_config_valid(2, {.capture2 = LptimCapture2Source::lptim1_lse}));
static_assert(PwmChannel<LptimPwm<Lptim<1>, 1, 999>>);
#if defined(LPTIM4_BASE)
static_assert(Lptim<4>::channels == 0 && !Lptim<4>::has_encoder && Lptim<6>::exti_line == 57);
static_assert(PwmChannel<LptimPwm<Lptim<4>, 0, 999>>);
#endif

using Clk = Clock<ClockSource::pll_hse, 250'000'000, 8'000'000>;
// A stated LSI rate: inside table 47's band, a whole number of ticks a
// second, at least 32 of them.
static_assert(lptim_ticker_config_valid(LptimTickerConfig{.source = LptimTickerSource::lsi, .lsi_hz = 33'600}));
static_assert(!lptim_ticker_config_valid(LptimTickerConfig{.source = LptimTickerSource::lsi, .lsi_hz = 33'000}));
static_assert(!lptim_ticker_config_valid(
    LptimTickerConfig{.shift = 10, .source = LptimTickerSource::lsi, .lsi_hz = 29'760}));
static_assert(lptim_ticker_config_valid(LptimTickerConfig{.shift = 10}));   // 32 ticks a second
using Tb = LptimTicker<>;
using TbLsi = LptimTicker<LptimTickerConfig{.instance = 2, .shift = 5, .source = LptimTickerSource::lsi, .lsi_hz = 32'000}>;
static_assert(Tb::ticks_per_second == 1024 && Tb::lap_ticks == 2048 && TbLsi::ticks_per_second == 1000);
static_assert(Tickless<Tb> && !Tickless<Ticker>);
using P = Stm32h5Platform<Tb>;
static_assert(Platform<P>);

template <uint8_t N>
void resource_verbs() {
    using L = Lptim<N>;
    L::init();
    L::kernel_clock(LptimClock::lse);
    if constexpr (pll3_present) {
        using PllClock = Clock<ClockSource::pll_hse, 250'000'000, 8'000'000, HseMode::crystal,
                               PllOutputs{.pll3_r = (N > 0 ? 50'000'000u : 0u)}>;
        (void)L::template kernel_clock<LptimClock::pll3_r>(PllClock{});
    }
    (void)L::kernel_clock_code();
    (void)L::kernel_clock_running();
    (void)L::configure({.prescaler = LptimPrescaler::div4, .trigger = LptimTrigger::rtc_alarm_a,
                        .trigger_edge = LptimTriggerEdge::rising, .timeout = true, .preload = true});
    (void)L::channel(0, {.capture = true, .edge = LptimClockPolarity::both, .divider = 3, .filter = LptimFilter::samples4});
    (void)L::channel(1, {.active_low = true});
    L::enable();
    (void)L::interrupts(LptimFlag::arrm | LptimFlag::cc1, true);
    (void)L::wait_dier_ok();
    (void)L::interrupts();
    (void)L::set_arr(100);
    (void)L::wait_arr_ok();
    (void)L::set_compare(0, 10);
    (void)L::wait_cmp_ok(0);
    (void)L::set_repetition(3);
    (void)L::wait_rep_ok();
    (void)L::arr();
    (void)L::compare(1);
    (void)L::start_continuous();
    (void)L::start_single();
    (void)L::count();
    (void)L::count_raw();
    (void)L::reset_count();
    (void)L::reset_on_read(false);
    (void)L::reset_on_read();
    (void)L::count_reset_pending();
    (void)L::status();
    L::clear_flags(LptimFlag::all);
    (void)L::isr();
    (void)L::wake_line(true);
    (void)L::wake_line();
    L::disable();
    L::release();
}

void lptim_verbs() {
    resource_verbs<1>();
    resource_verbs<2>();
#if defined(LPTIM3_BASE)
    resource_verbs<3>();
    resource_verbs<4>();
    resource_verbs<5>();
    resource_verbs<6>();
#endif
    constexpr PinSel ch2{'B', 4, PinFunction::af4};
    LptimPad<ch2>::claim();
    LptimPad<ch2>::claim_input(PinPull::up);
    LptimPad<ch2>::release();
    using Pwm = LptimPwm<Lptim<1>, 1, 327>;
    (void)Pwm::setup(LptimPrescaler::div1);
    Pwm::duty(100);
    (void)Pwm::duty();
    (void)LptimPeriodicTick<Lptim<1>>::setup(LptimPrescaler::div32, 1023);
    LptimPeriodicTick<Lptim<1>>::stop();
    (void)LptimCounter<Lptim<2>>::setup();
    (void)LptimCounter<Lptim<2>>::count32();
    (void)LptimCounter<Lptim<2>>::isr();
    using Cap = LptimCapture<Lptim<1>, 1>;
    (void)Cap::setup(LptimPrescaler::div16, LptimCapture2Source::lptim1_lse, 3);
    (void)Cap::interval();
    Cap::restart();
    (void)LptimEncoder<Lptim<1>>::setup(999);
    (void)LptimEncoder<Lptim<1>>::position();
    (void)LptimEncoder<Lptim<1>>::went_up();
    (void)Tb::init(Clk{});
    (void)Tb::ticks();
    (void)Tb::millis();
    (void)Tb::secs();
    TimeStamp ts;
    Tb::now(ts);
    (void)Tb::arm_wake(Tb::ticks(), Tb::ticks() + 10);
    (void)Tb::park();
    (void)Tb::isr();
    (void)TbLsi::init(Clk{});
    (void)TbLsi::millis();
    P::idle_until(std::optional<uint32_t>{100u});
    P::idle_until(std::nullopt);
}
#endif
