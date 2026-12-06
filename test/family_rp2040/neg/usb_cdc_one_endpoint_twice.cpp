// Must FAIL: the notification endpoint and the bulk pair are two numbers.
#include "rp2040/platform.hpp"
#include "rp2040/usb.hpp"
#include "util/usb/cdc_port.hpp"

using Port = brio::UsbCdcPort<brio::Usb, brio::Rp2040Platform<>, 0, 2, 2>;
bool f() { return Port::configure(); }
