// Must FAIL: a class typed on core 1's platform under a device of core 0's.
// The guard a port takes and the pending bit pend() sets are its core's, and
// the controller's line is enabled on the device's core only.
#include "rp2040/clock.hpp"
#include "rp2040/platform.hpp"
#include "rp2040/usb.hpp"
#include "util/usb/cdc_port.hpp"
#include "util/usb/usb_device.hpp"

using Port = brio::UsbCdcPort<brio::Usb, brio::Rp2040Platform<1>>;
struct D {
    static constexpr auto device = brio::usb_device_descriptor({.vendor_id = 1, .product_id = 1});
    static constexpr auto configuration = brio::usb_concat(
        brio::usb_configuration_head(9 + Port::descriptor_bytes, Port::interface_count), Port::descriptors);
    static std::span<const uint8_t> string(uint8_t) { return {}; }
};
using Dev = brio::UsbControlPlane<brio::Usb, brio::Rp2040Platform<0>,
                                  brio::Clock<brio::ClockSource::pll, 125'000'000>, D, Port>;
void f() { Dev::init(); }
