// A bulk endpoint of 128 bytes: full speed's ceiling, and every buffer the
// packet memory lays out, is 64 (RM0481 61.5.2, 61.7), refused at init<>().
// mcu: stm32h562xx@64
#include <span>
#include "stm32h5/clock.hpp"
#include "stm32h5/usb.hpp"
using namespace brio;
struct D {
    static constexpr auto device = usb_device_descriptor({.vendor_id = 0x1209, .product_id = 1});
    static constexpr auto configuration =
        usb_concat(usb_configuration_head(16, 1), usb_endpoint_descriptor(usb_ep_out(1), UsbEndpointType::bulk, 128));
    static std::span<const uint8_t> string(uint8_t) { return {}; }
};
void f() { (void)Usb::init<D, UsbKernel::hsi48>(Clock<ClockSource::pll_hse, 250'000'000, 8'000'000>{}); }
