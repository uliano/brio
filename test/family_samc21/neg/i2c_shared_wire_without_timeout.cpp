// mcu: samc21j18a
// expect: only the arbiter's timeout can end
// The SERCOM host declared on a wire shared with another host has a START a
// foreign tenure can park until only the arbiter's timeout answers
// (util/i2c_bus.hpp's OnSharedWire, util/bus_master.hpp's
// bus_needs_timeout()): an I2cBus over it with no timeout_ticks does not
// compile.
#include "samc21/platform.hpp"
#include "samc21/i2c.hpp"
#include "util/i2c_bus.hpp"
using namespace brio;
constexpr I2cPads pads{
    .sda_pin = {'A', 8, PinFunction::c},
    .scl_pin = {'A', 9, PinFunction::c},
};
using Host = OnSharedWire<I2cHost<0, pads>>;
using SharedBus = I2cBus<Host, SamPlatform>;
void f() { SharedBus::init(); }
