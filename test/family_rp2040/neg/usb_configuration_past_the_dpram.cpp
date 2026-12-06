// Must FAIL: a configuration whose endpoints the controller's 3712 bytes of
// buffers cannot hold - thirty ports' worth of bulk OUT endpoints is refused
// at compile time instead of at the host's SET_CONFIGURATION.
#include <array>

#include "rp2040/clock.hpp"
#include "rp2040/platform.hpp"
#include "rp2040/usb.hpp"
#include "util/usb/cdc_port.hpp"
#include "util/usb/usb_device.hpp"

using Port = brio::UsbCdcPort<brio::Usb, brio::Rp2040Platform<>>;
constexpr auto bulk_out = brio::usb_endpoint_descriptor(0x05, brio::UsbEndpointType::bulk, 64);
struct D {
    static constexpr auto device = brio::usb_device_descriptor({.vendor_id = 1, .product_id = 1});
    static constexpr auto configuration = brio::usb_concat(
        brio::usb_configuration_head(9 + Port::descriptor_bytes, Port::interface_count), Port::descriptors,
        bulk_out, bulk_out, bulk_out, bulk_out, bulk_out, bulk_out, bulk_out, bulk_out, bulk_out, bulk_out,
        bulk_out, bulk_out, bulk_out, bulk_out, bulk_out, bulk_out, bulk_out, bulk_out, bulk_out, bulk_out,
        bulk_out, bulk_out, bulk_out, bulk_out, bulk_out, bulk_out, bulk_out, bulk_out, bulk_out, bulk_out);
    static std::span<const uint8_t> string(uint8_t) { return {}; }
};
using Dev = brio::UsbControlPlane<brio::Usb, brio::Rp2040Platform<>,
                                  brio::Clock<brio::ClockSource::pll, 125'000'000>, D, Port>;
void f() { Dev::init(); }
