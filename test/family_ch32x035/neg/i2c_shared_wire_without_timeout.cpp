// mcu: ch32x035f8
// expect: only the arbiter's timeout can end
// The I2C host declared on a wire shared with another host has a START a
// foreign tenure can park until only the arbiter's timeout answers
// (util/i2c_bus.hpp's OnSharedWire, util/bus_master.hpp's
// bus_needs_timeout()): an I2cBus over it with no timeout_ticks does not
// compile.
#include "ch32x035/platform.hpp"
#include "ch32x035/i2c.hpp"
#include "util/i2c_bus.hpp"
using namespace brio;
using Host = OnSharedWire<I2cHost<1>>;
using SharedBus = I2cBus<Host, Ch32x035Platform<>>;
void f() { SharedBus::init(); }
