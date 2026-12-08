// mcu: ch32v203f6 ch32v203g6 ch32v203g8 ch32v203k6 ch32v203k8 ch32v203c6 ch32v203c8 ch32v203rb
// A configuration whose buffers do not fit the packet memory the program
// gives the USB: two CDC ports (464 bytes with the table and endpoint
// zero) under the default 384, what CAN leaves. The device refuses it at
// compile time through the controller's fits().
#include <span>
#include "ch32vx03/clock.hpp"
#include "ch32vx03/platform.hpp"
#include "ch32vx03/usb.hpp"
#include "kernel/tenuto.hpp"
#include "util/usb/cdc_port.hpp"
#include "util/usb/usb_device.hpp"
using P = brio::Ch32vx03Platform<>;
using A = brio::UsbCdcPort<brio::Usbd<>, P>;
using B = brio::UsbCdcPort<brio::Usbd<>, P, 2, 3, 4>;
struct Descriptors {
    static constexpr auto device = brio::usb_device_descriptor({.vendor_id = 0x1209, .product_id = 0x0001});
    static constexpr auto configuration = brio::usb_concat(
        brio::usb_configuration_head(9 + A::descriptor_bytes + B::descriptor_bytes, 4), A::descriptors, B::descriptors);
    static std::span<const uint8_t> string(uint8_t) { return {}; }
};
using Device = brio::UsbControlPlane<brio::Usbd<>, P, brio::Clock<brio::ClockSource::pll, 48'000'000>, Descriptors, A, B>;
void f() { Device::init(); }
