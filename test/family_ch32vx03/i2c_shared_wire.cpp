// mcu: ch32v203f8 ch32v203g6 ch32v203g8 ch32v203k6 ch32v203k8 ch32v203c6 ch32v203c8 ch32v203rb ch32v303cb ch32v303rb ch32v303rc ch32v303vc
// The positive twin of neg/i2c_shared_wire_without_timeout.cpp: the I2C
// host declared on a wire shared with another host (util/i2c_bus.hpp's
// OnSharedWire) compiles under an I2cBus with the arbiter's timeout, the
// refusal's form with timeout_ticks given and nothing else changed.
#include "ch32vx03/platform.hpp"
#include "ch32vx03/i2c.hpp"
#include "util/i2c_bus.hpp"

using namespace brio;

using Host = OnSharedWire<I2cHost<1>>;
static_assert(bus_needs_timeout<Host>() && !bus_needs_timeout<I2cHost<1>>());
using SharedBus = I2cBus<Host, Ch32vx03Platform<>, 4, BusPassThrough, 20>;

void shared_bus_surface() { SharedBus::init(); }
