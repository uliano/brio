// mcu: avr128db48 avr64ea48
// expect: only the arbiter's timeout can end
// A TWI host declared on a wire shared with another host has a START
// only the arbiter's timeout answers (avrxt/twi.hpp, the host's
// shared_wire_needs_timeout): an I2cBus over OnSharedWire<Host> with no
// timeout_ticks does not compile (util/bus_master.hpp,
// bus_needs_timeout()).
#include "avrxt/platform.hpp"
#include "avrxt/twi.hpp"
#include "util/i2c_bus.hpp"
using namespace brio;
using Host = OnSharedWire<I2cHost<0>>;
using SharedBus = I2cBus<Host, AvrPlatform>;
void f() { SharedBus::init(); }
