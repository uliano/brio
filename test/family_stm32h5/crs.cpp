// CRS family smoke TU: stm32h5/crs.hpp over every header of the pack. The verbs
// that start and stop the loop compile where the HSI48's trimming step was read
// (crs_known); neg/crs_trim_step_unread.cpp proves the refusal.
#include <stdint.h>

#include "stm32h5/clock.hpp"
#include "stm32h5/crs.hpp"

using namespace brio;

static_assert(crs_usb_felim == (crs_known ? 90 : 30));
static_assert(Crs::trim_max == 63 && Crs::trim_middle == 32);
static_assert(crs_config_ok(CrsConfig{}));
static_assert(!crs_config_ok(CrsConfig{.reload = 128 * 90, .felim = 90}));
static_assert(!crs_config_ok(CrsConfig{.felim = 0}));

template <bool known>
void exercise_crs() {
    if constexpr (known) {
        using C = CrsOn<known>;
        Rcc::hsi48_enable(true);
        volatile bool ok = Rcc::hsi48_wait_ready() && C::start({});
        ok = C::start({.sync = CrsSync::lse, .divider_log2 = 5, .falling_edge = true, .reload = crs_reload_for(1024), .felim = 60,
                         .autotrim = false});
        ok = C::set_trim(3) && C::running() && C::autotrim();
        C::autotrim(true);
        C::software_sync();
        C::clear();
        const CrsStatus s = C::status();
        volatile int32_t e = C::error_ppm() + C::error_ppm(46'875) + s.fecap + C::trim();
        (void)ok;
        (void)e;
        C::stop();
    }
}

template void exercise_crs<crs_known>();
