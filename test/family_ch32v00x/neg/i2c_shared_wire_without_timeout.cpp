// mcu: ch32v006k8 ch32v003f4
// expect: only the arbiter's timeout can end
// The I2C host declared on a wire shared with another host has a START a
// foreign tenure can park until only the arbiter's timeout answers
// (util/i2c_bus.hpp's OnSharedWire, util/bus_master.hpp's
// bus_needs_timeout()): an I2cBus over it with no timeout_ticks does not
// compile.
#include "ch32v00x/platform.hpp"
#include "ch32v00x/i2c.hpp"
#include "util/i2c_bus.hpp"
using namespace brio;
using Host = OnSharedWire<I2cHost<1>>;
using SharedBus = I2cBus<Host, Ch32v00xPlatform<>>;
void f() { SharedBus::init(); }
