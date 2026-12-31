// CRS family smoke TU: stm32g4/crs.hpp over every header of the pack.
#include <stdint.h>

#include "stm32g4/clock.hpp"
#include "stm32g4/crs.hpp"

using namespace brio;

static_assert(crs_usb_felim == 74);
static_assert(Crs::trim_max == 127 && Crs::trim_middle == 64);
static_assert(crs_config_ok(CrsConfig{}));
static_assert(!crs_config_ok(CrsConfig{.reload = 128 * 90, .felim = 90}));
static_assert(!crs_config_ok(CrsConfig{.felim = 0}));

void exercise_crs() {
    Rcc::hsi48_enable(true);
    volatile bool ok = Rcc::hsi48_wait_ready() && Crs::start({});
    ok = Crs::start({.sync = CrsSync::lse, .divider_log2 = 5, .falling_edge = true, .reload = crs_reload_for(1024), .felim = 60,
                     .autotrim = false});
    ok = Crs::set_trim(3) && Crs::running() && Crs::autotrim();
    Crs::autotrim(true);
    Crs::software_sync();
    Crs::clear();
    const CrsStatus s = Crs::status();
    volatile int32_t e = Crs::error_ppm() + Crs::error_ppm(46'875) + s.fecap + Crs::trim();
    (void)ok;
    (void)e;
    Crs::stop();
}
