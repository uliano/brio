// expect: only the arbiter's timeout can end
// The DesignWare I2C host declared on a wire shared with another host has a
// tenure that waits for another master's STOP, which only the arbiter's
// timeout answers if it never comes (util/i2c_bus.hpp's OnSharedWire,
// util/bus_master.hpp's bus_needs_timeout()): an I2cBus over it with no
// timeout_ticks does not compile.
#include "rp2350/platform.hpp"
#include "rp2350/i2c.hpp"
#include "util/i2c_bus.hpp"
using namespace brio;
constexpr I2cPins host_pins{.scl = 13, .sda = 12};
using Host = OnSharedWire<I2cHost<0, host_pins>>;
using SharedBus = I2cBus<Host, Rp2350Platform<>>;
void f() { SharedBus::init(); }
