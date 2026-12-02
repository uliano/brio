// The block wants an APB2 clock of 12 MHz at least (RM0481 61.5.2's note):
// a clock task at the CSI's 4 MHz is refused.
// mcu: stm32h562xx@64
#include <span>
#include "stm32h5/clock.hpp"
#include "stm32h5/usb.hpp"
#include "util/usb/device.hpp"
struct D {
    static constexpr auto device = brio::usb_device_descriptor({.vendor_id = 0x1209, .product_id = 1});
    static constexpr auto configuration = brio::usb_configuration_head(9, 0);
    static std::span<const uint8_t> string(uint8_t) { return {}; }
};
void f() { (void)brio::Usb::init<D>(brio::Clock<brio::ClockSource::csi, 4'000'000>{}); }
