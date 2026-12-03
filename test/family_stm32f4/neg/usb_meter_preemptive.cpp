// mcu: stm32f411xe stm32f446xx
// Must FAIL: the launch meter tells a wrapped packet by its second guard,
// which under a preemptive kernel every write takes.
#include "stm32f4/platform.hpp"
#include "stm32f4/usb.hpp"
#include "util/usb/cdc.hpp"
#include "util/usb/cdc_meter.hpp"

struct Ruler {
    static uint32_t now() { return 0; }
    static constexpr uint32_t hz() { return 1'000'000u; }
};
using P = brio::MeteredGuard<brio::Stm32f4RubatoPlatform<>, Ruler>;
using Cdc = brio::UsbCdcAcm<brio::UsbFs, P>;
bool f(uint8_t& next) { return brio::cdc_launch_costs<Cdc, P, Ruler>(next).all_taken; }
