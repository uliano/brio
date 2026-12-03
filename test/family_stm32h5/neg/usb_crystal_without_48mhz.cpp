// The Clock type runs from the crystal and no PLL output of it is 48 MHz:
// init<Descriptors>() would have to fall back to the HSI48 in silence, so
// it is refused, with the line to add in the message.
// mcu: stm32h562xx@64
#include <span>
#include "stm32h5/clock.hpp"
#include "stm32h5/usb.hpp"
struct D {
    static constexpr auto device = brio::usb_device_descriptor({.vendor_id = 0x1209, .product_id = 1});
    static constexpr auto configuration = brio::usb_configuration_head(9, 0);
    static std::span<const uint8_t> string(uint8_t) { return {}; }
};
void f() { (void)brio::Usb::init<D>(brio::Clock<brio::ClockSource::pll_hse, 250'000'000, 8'000'000>{}); }
