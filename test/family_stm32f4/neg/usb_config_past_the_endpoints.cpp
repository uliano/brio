// A configuration naming endpoint 6: the OTG_FS has the numbers 0 to 3, or 0 to 5
// (RM0383 22.2.3, RM0390 table 221), refused where the device is named: the controller's
// fits() is false and UsbControlPlane asserts it.
// mcu: stm32f411xe stm32f446xx
#include <span>
#include "stm32f4/clock.hpp"
#include "stm32f4/platform.hpp"
#include "stm32f4/usb.hpp"
#include "util/usb/cdc_port.hpp"
#include "util/usb/usb_device.hpp"
using namespace brio;
struct D {
    static constexpr auto device = usb_device_descriptor({.vendor_id = 0x1209, .product_id = 1});
    static constexpr auto configuration = usb_concat(
        usb_configuration_head(9 + 7, 1), usb_endpoint_descriptor(usb_ep_in(6), UsbEndpointType::bulk, 64));
    static std::span<const uint8_t> string(uint8_t) { return {}; }
};
using P = Stm32f4Platform<>;
using Serial = UsbCdcPort<UsbFs, P>;
using Device = UsbControlPlane<UsbFs, P, Clock<ClockSource::pll_hse, 96'000'000, 25'000'000>, D, Serial>;
void f() { Device::init(); }
