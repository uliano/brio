// An I2cHost brought up under a DynamicClock whose users do not name it is
// REFUSED: its TIMINGR would stay solved for a rate that is gone.
// mcu: stm32g474xx stm32g431xx
// expect: does not list it among its Users
#include "stm32g4/clock.hpp"
#include "stm32g4/i2c.hpp"
#include "stm32g4/ticker.hpp"
using namespace brio;
constexpr I2cPins pins{.scl = {'A', 15, PinFunction::af4}, .sda = {'B', 7, PinFunction::af4}};
using Dyn = DynamicClock<Rates<Clock<ClockSource::hsi, 16'000'000>>, Ticker>;
bool f() { return I2cHost<1, pins>::init(Dyn{}); }
