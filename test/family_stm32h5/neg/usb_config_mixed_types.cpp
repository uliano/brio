// The two directions of one endpoint number with two types: they share one
// register and so one UTYPE (RM0481 61.6.7), refused at init<>().
// mcu: stm32h562xx@64
#include <span>
#include "stm32h5/clock.hpp"
#include "stm32h5/usb.hpp"
using namespace brio;
struct D {
    static constexpr auto device = usb_device_descriptor({.vendor_id = 0x1209, .product_id = 1});
    static constexpr auto configuration =
        usb_concat(usb_configuration_head(23, 1), usb_endpoint_descriptor(usb_ep_out(1), UsbEndpointType::bulk, 64),
                   usb_endpoint_descriptor(usb_ep_in(1), UsbEndpointType::interrupt, 8, 10));
    static std::span<const uint8_t> string(uint8_t) { return {}; }
};
void f() { (void)Usb::init<D, UsbKernel::hsi48>(Clock<ClockSource::pll_hse, 250'000'000, 8'000'000>{}); }
