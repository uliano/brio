// The USB on PLL3's Q output at 48 MHz with PLL3 fed by the HSI: refused -
// full speed allows 0.25 % and nothing trims a PLL (DS14258 tables 45, 46).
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
                      brio::PllOutputs{.pll3_q = 48'000'000, .pll3_root = brio::PllRoot::hsi}>;
void f() { (void)brio::Usb::init<D, brio::UsbKernel::pll3_q>(C{}); }
