// The positive twin of neg/i2c_shared_wire_without_timeout.cpp: the SERCOM
// host declared on a wire shared with another host (util/i2c_bus.hpp's
// OnSharedWire) compiles under an I2cBus with the arbiter's timeout, the
// refusal's form with timeout_ticks given and nothing else changed.
#include "samc21/platform.hpp"
#include "samc21/i2c.hpp"
#include "util/i2c_bus.hpp"

using namespace brio;

constexpr I2cPads pads{
    .sda_pin = {'A', 8, PinFunction::c},
    .scl_pin = {'A', 9, PinFunction::c},
};
using Host = OnSharedWire<I2cHost<0, pads>>;
static_assert(bus_needs_timeout<Host>() && !bus_needs_timeout<I2cHost<0, pads>>());
using SharedBus = I2cBus<Host, SamPlatform, 4, BusPassThrough, ticks_from_ms<SamPlatform>(250)>;

void shared_bus_surface() { SharedBus::init(); }
