// The positive twins of neg/i2c_shared_wire_without_timeout.cpp and
// neg/fmpi2c_shared_wire_without_timeout.cpp: the classic I2C host, and the
// FMPI2C host where the header declares the block, declared on a wire
// shared with another host (util/i2c_bus.hpp's OnSharedWire) compile under
// an I2cBus with the arbiter's timeout - the refusals' forms with
// timeout_ticks given and nothing else changed.
#include "stm32f4/platform.hpp"
#include "stm32f4/i2c.hpp"
#include "stm32f4/fmpi2c.hpp"
#include "util/i2c_bus.hpp"

using namespace brio;

using P = Stm32f4Platform<>;
constexpr I2cPins i2c1_pins{.scl = {'B', 6, PinFunction::af4}, .sda = {'B', 7, PinFunction::af4}};
using Host = OnSharedWire<I2cHost<1, i2c1_pins>>;
static_assert(bus_needs_timeout<Host>() && !bus_needs_timeout<I2cHost<1, i2c1_pins>>());
using SharedBus = I2cBus<Host, P, 4, BusPassThrough, ticks_from_ms<P>(250)>;

void shared_bus_surface() { SharedBus::init(); }

#if defined(FMPI2C1_BASE)
constexpr FmpI2cPins fmp_pins{.scl = {'C', 6, PinFunction::af4}, .sda = {'C', 7, PinFunction::af4}};
using FmpHost = OnSharedWire<FmpI2cHost<1, fmp_pins>>;
static_assert(bus_needs_timeout<FmpHost>() && !bus_needs_timeout<FmpI2cHost<1, fmp_pins>>());
using SharedFmpBus = I2cBus<FmpHost, P, 4, BusPassThrough, ticks_from_ms<P>(250)>;

void shared_fmp_bus_surface() { SharedFmpBus::init(); }
#endif
