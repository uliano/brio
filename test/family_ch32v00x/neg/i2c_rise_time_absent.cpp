// mcu: ch32v006k8 ch32v003f4
// The block of these parts ends at CKCFGR: no rise-time register, so init()
// takes no rise time.
#include "ch32v00x/clock.hpp"
#include "ch32v00x/i2c.hpp"

void f() {
    constexpr brio::Clock<brio::ClockSource::internal, 24'000'000> clock;
    (void)brio::I2cHost<1>::init(clock, brio::I2cDuty::ratio_2, 300);
}
