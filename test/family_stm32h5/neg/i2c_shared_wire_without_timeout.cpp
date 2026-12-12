// mcu: stm32h562xx
// The I2C host declared on a wire shared with another host has a START a
// foreign tenure can park until only the arbiter's timeout answers
// (util/i2c_bus.hpp's OnSharedWire, util/bus_master.hpp's
// bus_needs_timeout()): an I2cBus over it with no timeout_ticks does not
// compile.
#include "stm32h5/platform.hpp"
#include "stm32h5/i2c.hpp"
#include "util/i2c_bus.hpp"
using namespace brio;
constexpr I2cPins i2c1_pins{
    .scl = {'B', 6, PinFunction::af4},
    .sda = {'B', 7, PinFunction::af4},
};
using Host = OnSharedWire<I2cHost<1, i2c1_pins>>;
using Bus = I2cBus<Host, Stm32h5Platform<>>;
void f() { Bus::init(); }
