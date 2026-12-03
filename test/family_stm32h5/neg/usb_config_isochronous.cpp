// An isochronous endpoint: not built, refused at init<>().
// mcu: stm32h562xx@100
#include <span>
#include "stm32h5/clock.hpp"
#include "stm32h5/usb.hpp"
using namespace brio;
struct D {
    static constexpr auto device = usb_device_descriptor({.vendor_id = 0x1209, .product_id = 1});
    static constexpr auto configuration = usb_concat(
        usb_configuration_head(16, 1), usb_endpoint_descriptor(usb_ep_in(1), UsbEndpointType::isochronous, 64, 1));
    static std::span<const uint8_t> string(uint8_t) { return {}; }
};
void f() { (void)Usb::init<D, UsbKernel::hsi48>(Clock<ClockSource::pll_hse, 250'000'000, 8'000'000>{}); }
