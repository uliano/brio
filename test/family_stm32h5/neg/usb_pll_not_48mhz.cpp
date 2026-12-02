// The USB on PLL1's Q output with the Clock type running it at 50 MHz, not
// the block's 48 (RM0481 61.4.3): refused.
// mcu: stm32h562xx@64
#include <span>
#include "stm32h5/clock.hpp"
#include "stm32h5/usb.hpp"
struct D {
    static constexpr auto device = brio::usb_device_descriptor({.vendor_id = 0x1209, .product_id = 1});
    static constexpr auto configuration = brio::usb_configuration_head(9, 0);
    static std::span<const uint8_t> string(uint8_t) { return {}; }
};
using C = brio::Clock<brio::ClockSource::pll_hse, 250'000'000, 8'000'000, brio::HseMode::crystal,
                      brio::PllOutputs{.pll1_q = 50'000'000}>;
void f() { (void)brio::Usb::init<D, brio::UsbKernel::pll1_q>(C{}); }
