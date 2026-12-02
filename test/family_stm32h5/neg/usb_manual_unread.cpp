// The USB device on a part whose block is absent (the H5Ex/H5Fx carry an
// OTG core instead) or whose reference manual was not read (the H503's
// RM0492) is refused by name.
// mcu: stm32h503xx stm32h5e5xx
#include <span>
#include "stm32h5/clock.hpp"
#include "stm32h5/usb.hpp"
struct D {
    static constexpr auto device = brio::usb_device_descriptor({.vendor_id = 0x1209, .product_id = 1});
    static constexpr auto configuration = brio::usb_configuration_head(9, 0);
    static std::span<const uint8_t> string(uint8_t) { return {}; }
};
void f() { (void)brio::Usb::init<D>(brio::Clock<brio::ClockSource::hsi, 32'000'000>{}); }
