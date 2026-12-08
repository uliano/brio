// mcu: ch32v203f8 ch32v203g8 ch32v203c6 ch32v203c8 ch32v203rb ch32v303cb ch32v303rb ch32v303rc ch32v303vc
// A number whose OUT one interface declares and whose IN another does: the
// OUT's class counts the two receptions an OUT with its number to itself
// takes, while the buffer register the IN shares holds one, so a credit
// would park at NAK. Refused at compile time through the controller's
// fits().
#include <span>
#include "ch32vx03/clock.hpp"
#include "ch32vx03/platform.hpp"
#include "ch32vx03/usbfs.hpp"
#include "util/usb/usb_device.hpp"
using P = brio::Ch32vx03Platform<>;
struct Descriptors {
    static constexpr auto device = brio::usb_device_descriptor({.vendor_id = 0x1209, .product_id = 0x0001});
    static constexpr auto configuration = brio::usb_concat(
        brio::usb_configuration_head(9 + 9 + 7 + 9 + 7, 2), brio::usb_interface_descriptor(0, 1, 0xFF, 0, 0),
        brio::usb_endpoint_descriptor(brio::usb_ep_out(2), brio::UsbEndpointType::bulk, 64),
        brio::usb_interface_descriptor(1, 1, 0xFF, 0, 0),
        brio::usb_endpoint_descriptor(brio::usb_ep_in(2), brio::UsbEndpointType::bulk, 64));
    static std::span<const uint8_t> string(uint8_t) { return {}; }
};
struct Null {
    static bool owns_interface(uint8_t) { return false; }
    static bool owns_endpoint(uint8_t) { return false; }
    static brio::UsbControlAnswer control(const brio::UsbSetup&) { return {}; }
    static brio::UsbControlAnswer control_data(const brio::UsbSetup&, std::span<const uint8_t>) { return {}; }
    static void control_reset() {}
    static void close() {}
    static bool configure() { return true; }
    static void reset() {}
    static void suspend(bool) {}
    static void in_done(uint8_t) {}
    static void out_done(uint8_t, std::span<const uint8_t>) {}
    static void out_lost(uint8_t) {}
    static void serve() {}
};
using Device = brio::UsbControlPlane<brio::Usbfs<>, P, brio::Clock<brio::ClockSource::pll, 48'000'000>, Descriptors, Null>;
void f() { Device::init(); }
