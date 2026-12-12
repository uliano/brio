// mcu: stm32g0b1xx
// The I2C host declared on a wire shared with another host has a START a
// foreign tenure can park until only the arbiter's timeout answers
// (util/i2c_bus.hpp's OnSharedWire, util/bus_master.hpp's
// bus_needs_timeout()): an I2cBus over it with no timeout_ticks does not
// compile.
#include "stm32g0/platform.hpp"
#include "stm32g0/i2c.hpp"
#include "util/i2c_bus.hpp"
using namespace brio;
constexpr I2cPins host_pins{
    .scl = {'B', 8, PinFunction::af6},
    .sda = {'B', 9, PinFunction::af6},
};
using Host = OnSharedWire<I2cHost<1, host_pins>>;
using Bus = I2cBus<Host, Stm32g0Platform<>>;
void f() { Bus::init(); }
