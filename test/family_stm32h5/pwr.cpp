// PWR family smoke TU: the voltage scale on every header (the clock task
// needs it at the reset state everywhere), and on every RM0481 class the
// low-power modes, the Stop prices, the wake-up pins, the monitors and the
// two sleep sites over both timebases (the H503 and the H5Ex/H5Fx refuse
// the low-power verbs by name, neg/pwr_manual_unread.cpp).
#include "kernel/platform.hpp"
#include "stm32h5/clock.hpp"
#include "stm32h5/pwr.hpp"

using namespace brio;

void scale_everywhere() {
    (void)Pwr::scale();
    (void)Pwr::active_scale();
    (void)Pwr::active_ready();
    (void)Pwr::set_scale(VoltageScale::vos3);
    (void)Pwr::pmsr();
}

static_assert(stop_config_valid(StopConfig{}));
static_assert(!stop_config_valid(StopConfig{StopScale::svos5, false, 0u}));
static_assert(stop_config_valid(StopConfig{StopScale::svos4, true, 0u}));
static_assert(!stop_config_valid(StopConfig{static_cast<StopScale>(0), false, 0u}));
static_assert(!pwr_mode_resets(PwrMode::stop) && pwr_mode_resets(PwrMode::standby));

#if !defined(STM32H503xx) && !defined(STM32H5E4xx) && !defined(STM32H5E5xx) && !defined(STM32H5F4xx) && \
    !defined(STM32H5F5xx)
#include "stm32h5/lptim_ticker.hpp"
#include "stm32h5/platform.hpp"
#include "stm32h5/sleep.hpp"
#include "util/power.hpp"

static_assert(Pwr::wakeup_pin_count == 8);
static_assert(PwrSram::sram1 != 0u && PwrSram::sram2 != 0u && PwrSram::sram3 != 0u);
static_assert(!stop_config_valid(StopConfig{StopScale::svos3, false, 0x80000000u}));
#if defined(STM32H562xx) || defined(STM32H563xx)
static_assert(Pwr::wakeup_pad(4).letter == 'C' && Pwr::wakeup_pad(4).pin == 13);
#if BRIO_STM32H5_PACKAGE_PINS == 64
static_assert(!Pwr::wakeup_pin_present(3) && !Pwr::wakeup_pin_present(8) && Pwr::wakeup_pin_present(7));
#elif BRIO_STM32H5_PACKAGE_PINS == 100
static_assert(!Pwr::wakeup_pin_present(3) && Pwr::wakeup_pin_present(8));
#endif
#endif

using Clk = Clock<ClockSource::pll_hse, 250'000'000, 8'000'000>;
using Tb = LptimTicker<>;
using Ps = Stm32h5Platform<>;
using Pt = Stm32h5Platform<Tb>;

using Plain = Stm32h5SleepSite<Clk>;
using PlainTickless = Stm32h5SleepSite<Clk, Tb>;
using Timed = Stm32h5TimedSleepSite<Ps, Clk>;
using TimedLsi = Stm32h5TimedSleepSite<Ps, Clk, TimedSleepConfig{RtcClockSource::lsi, 0, false}>;
static_assert(SleepSite<Plain> && SleepSite<PlainTickless> && SleepSite<Timed>);
static_assert(Plain::pauses_tick && !PlainTickless::pauses_tick);
static_assert(Plain::deep_price.scale == StopScale::svos5 && PlainTickless::deep_price.scale == StopScale::svos3);
static_assert(Timed::rate_hz == 32'768u && TimedLsi::rate_hz == 33'600u);
static_assert(!timed_sleep_config_valid(TimedSleepConfig{RtcClockSource::hse, 0, false}));
static_assert(!timed_sleep_config_valid(TimedSleepConfig{RtcClockSource::lse, 32'000u, false}));

void modes() {
    (void)Pwr::arm(PwrMode::sleep);
    (void)Pwr::arm(PwrMode::stop, StopConfig{StopScale::svos4, true, PwrSram::sram2});
    (void)Pwr::stop_config();
    (void)Pwr::shut_off_allowed(PwrSram::sram3);
    (void)Pwr::mode();
    Pwr::enter(PwrMode::stop);
    Pwr::enter(PwrMode::standby, true);
    (void)Pwr::stop_flag();
    (void)Pwr::standby_flag();
    Pwr::clear_mode_flags();
    (void)Pwr::wakeup_pin(1, true, false, WakeupPull::down);
    (void)Pwr::wakeup_pin<4>(true, false, WakeupPull::down);
    (void)Pwr::wakeup_flag(4);
    (void)Pwr::wakeup_flags();
    Pwr::clear_wakeup_flags();
    Pwr::io_retention(true);
    Pwr::jtag_io_retention(false);
    (void)Pwr::pvd(true, PvdLevel::v2_85);
    (void)Pwr::pvd_below();
    Pwr::avd(true, AvdLevel::v2_8);
    (void)Pwr::avd_below();
    (void)Pwr::vddio2_ready();
    (void)Pwr::backup_monitors(true);
    (void)Pwr::vbat_low();
    (void)Pwr::temperature_high();
    (void)Pwr::vbat_charging(false);
    (void)Pwr::debug_in_stop();
    Pwr::debug_low_power(false);
    Pwr::sleep_on_exit(false);
    Pwr::event_on_pending(false);
    Rcc::stop_wake_on_csi(true);
    Rcc::stop_kernel_wake_on_csi(false);
    Rcc::hsi_on_in_stop(true);
    Rcc::csi_on_in_stop(false);
}

template <class S>
void site() {
    (void)S::arm(SleepDepth::deep);
    (void)S::armed();
    S::disarm();
    (void)S::resume_clock();
}

void sites() {
    site<Plain>();
    site<PlainTickless>();
    (void)Timed::init();
    (void)Timed::arm(SleepDepth::standby);
    Timed::disarm();
    (void)Timed::place_alarm(1500);
    Timed::isr();
    (void)TimedLsi::init();
}
#endif
