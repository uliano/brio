// mcu: stm32f446xx
// expect: only the arbiter's timeout can end
// The FMPI2C host declared on a wire shared with another host has a START
// a foreign tenure can park until only the arbiter's timeout answers
// (util/i2c_bus.hpp's OnSharedWire, util/bus_master.hpp's
// bus_needs_timeout()): an I2cBus over it with no timeout_ticks does not
// compile.
#include "stm32f4/platform.hpp"
#include "stm32f4/fmpi2c.hpp"
#include "util/i2c_bus.hpp"
using namespace brio;
constexpr FmpI2cPins fmp_pins{.scl = {'C', 6, PinFunction::af4}, .sda = {'C', 7, PinFunction::af4}};
using Host = OnSharedWire<FmpI2cHost<1, fmp_pins>>;
using SharedBus = I2cBus<Host, Stm32f4Platform<>>;
void f() { SharedBus::init(); }
