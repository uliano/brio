// Must FAIL: the launch meter writes whole packets from idle, and a transmit
// ring of 64 bytes of storage holds 63.
#include "rp2040/platform.hpp"
#include "rp2040/usb.hpp"
#include "util/usb/cdc.hpp"
#include "util/usb/cdc_meter.hpp"

struct Ruler {
    static uint32_t now() { return 0; }
    static constexpr uint32_t hz() { return 1'000'000u; }
};
using P = brio::MeteredGuard<brio::Rp2040Platform<>, Ruler>;
using Cdc = brio::UsbCdcAcm<brio::Usb, P, 0, 1, 2, 256, 64>;
bool f(uint8_t& next) { return brio::cdc_launch_costs<Cdc, P, Ruler>(next).all_taken; }
