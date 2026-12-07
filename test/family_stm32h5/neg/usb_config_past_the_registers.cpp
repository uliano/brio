// A configuration naming eight endpoint numbers: the block has seven
// registers past endpoint zero (RM0481 61.6.7), refused where the device is named: the
// controller's fits() is false and UsbControlPlane asserts it.
// mcu: stm32h562xx@64
#include <span>
#include "stm32h5/clock.hpp"
#include "stm32h5/platform.hpp"
#include "stm32h5/usb.hpp"
#include "util/usb/cdc_port.hpp"
#include "util/usb/usb_device.hpp"
using namespace brio;
struct D {
    static constexpr auto device = usb_device_descriptor({.vendor_id = 0x1209, .product_id = 1});
    static constexpr auto configuration = usb_concat(
        usb_configuration_head(9 + 8 * 7, 1), usb_endpoint_descriptor(usb_ep_out(1), UsbEndpointType::bulk, 64),
        usb_endpoint_descriptor(usb_ep_out(2), UsbEndpointType::bulk, 64),
        usb_endpoint_descriptor(usb_ep_out(3), UsbEndpointType::bulk, 64),
        usb_endpoint_descriptor(usb_ep_out(4), UsbEndpointType::bulk, 64),
        usb_endpoint_descriptor(usb_ep_out(5), UsbEndpointType::bulk, 64),
        usb_endpoint_descriptor(usb_ep_out(6), UsbEndpointType::bulk, 64),
        usb_endpoint_descriptor(usb_ep_out(7), UsbEndpointType::bulk, 64),
        usb_endpoint_descriptor(usb_ep_in(8), UsbEndpointType::bulk, 64));
    static std::span<const uint8_t> string(uint8_t) { return {}; }
};
using P = Stm32h5Platform<>;
using Serial = UsbCdcPort<Usb, P>;
using Device = UsbControlPlane<Usb, P, Clock<ClockSource::pll_hse, 250'000'000, 8'000'000>, D, Serial>;
void f() { Device::init(); }
