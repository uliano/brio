// Sleep family smoke TU, both parts: PWR's verbs, the AWU's arithmetic
// (the same table on both), each part's PVD levels, the two
// sites satisfying util/power.hpp's SleepSite over a static and a
// dynamic clock, the timed site's AWU vector body, and a PowerManager
// over each.
#include "ch32v00x/clock.hpp"
#include "ch32v00x/exti.hpp"
#include "ch32v00x/platform.hpp"
#include "ch32v00x/sleep.hpp"
#include "kernel/active_object.hpp"
#include "util/power.hpp"

using namespace brio;

using P = Managed<Ch32v00xPlatform<>>;
using Fast = Clock<ClockSource::pll, 48'000'000>;
struct Follower {
    static constexpr bool serves(uint32_t) { return true; }
    static brio::ClockReady prepare(uint32_t) { return brio::ClockReady::ready; }
    static void commit(uint32_t) {}
};
using Dyn = DynamicClock<Fast, Follower>;

static_assert(awu_prescaler_divider(0) == 1 && awu_prescaler_divider(1) == 1);
static_assert(awu_prescaler_divider(2) == 2 && awu_prescaler_divider(13) == 4096);
static_assert(awu_prescaler_divider(14) == 10240 && awu_prescaler_divider(15) == 61440);
static_assert(Awu::period_us(13, 63, 128'000) == 2'048'000);   // the longest at the nominal rate
static_assert(Awu::period_us(0, 0, 128'000) == 7);
static_assert(exti_line_awu == 9 && exti_line_pvd == 8);
// Each part's PVD table: the lowest and the highest rising threshold.
static_assert(pvd_rising_mv(pvd_level_lowest) == (device::part == Ch32Part::v003 ? 2850u : 1870u));
static_assert(pvd_rising_mv(pvd_level_highest) == (device::part == Ch32Part::v003 ? 4400u : 2660u));
static_assert(pwr_pls_mask == (device::part == Ch32Part::v003 ? 0xE0u : 0x60u));

using Plain = Ch32SleepSite<Fast>;
using Timed = Ch32TimedSleepSite<P, Fast>;
using TimedDyn = Ch32TimedSleepSite<P, Dyn>;
static_assert(SleepSite<Plain> && SleepSite<Timed> && SleepSite<TimedDyn>);

using Manager = PowerManager<P, Timed>;
static_assert(ActiveObject<Manager>);

using Button = ExtInt<'D', 4>;

void sleep_verbs() {
    Pwr::standby(true);
    (void)Pwr::standby();
    Pwr::ldo(pwr_ldo_saving);
    (void)Pwr::ldo();
    Pwr::pvd(true, pvd_level_highest);
    Pwr::pvd(true);
    (void)Pwr::pvd();
    (void)Pwr::supply_low();
    Pwr::flash_low_power(true);
    (void)Awu::init(true);
    Awu::arm(13, 63);
    (void)Awu::enabled();
    (void)Awu::fired();
    Awu::clear();
    Awu::disarm();
    (void)Plain::arm(SleepDepth::deep);
    (void)Plain::armed();
    Plain::disarm();
    (void)Timed::init();
    (void)Timed::lsi_hz();
    (void)Timed::arm(SleepDepth::standby);
    Timed::awu_isr();
    Timed::disarm();
    (void)Timed::last_advance();
    (void)TimedDyn::init();
    Button::init(true, false);
    Button::interrupt(true);
    Button::soft();
    (void)Button::flag();
    Button::clear();
    Exti::port(3, 2);
    (void)Exti::flags();
    Manager::init();
}
