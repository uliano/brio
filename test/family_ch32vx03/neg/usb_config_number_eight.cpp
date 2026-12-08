// mcu: ch32v203f6 ch32v203g6 ch32v203g8 ch32v203k6 ch32v203k8 ch32v203c6 ch32v203c8 ch32v203rb
// Endpoint numbers 8 to 15: the register is the number on this driver,
// eight registers, so a configuration naming endpoint 8 is refused at
// compile time through the controller's fits().
#include <span>
#include "ch32vx03/clock.hpp"
#include "ch32vx03/platform.hpp"
#include "ch32vx03/usb.hpp"
#include "util/usb/cdc_port.hpp"
#include "util/usb/usb_device.hpp"
using P = brio::Ch32vx03Platform<>;
using Port = brio::UsbCdcPort<brio::Usbd<512>, P, 0, 1, 8>;
struct Descriptors {
    static constexpr auto device = brio::usb_device_descriptor({.vendor_id = 0x1209, .product_id = 0x0001});
    static constexpr auto configuration =
        brio::usb_concat(brio::usb_configuration_head(9 + Port::descriptor_bytes, 2), Port::descriptors);
    static std::span<const uint8_t> string(uint8_t) { return {}; }
};
using Device = brio::UsbControlPlane<brio::Usbd<512>, P, brio::Clock<brio::ClockSource::pll, 48'000'000>, Descriptors, Port>;
void f() { Device::init(); }
