// SCL and SDA on one pad is no bus.
// mcu: stm32g474xx
// expect: these pads are not this I2C's bus
#include "stm32g4/clock.hpp"
#include "stm32g4/i2c.hpp"
constexpr brio::I2cPins pins{.scl = {'B', 7, brio::PinFunction::af4}, .sda = {'B', 7, brio::PinFunction::af4}};
constexpr brio::Clock<brio::ClockSource::hsi, 16'000'000> sys;
bool f() { return brio::I2cHost<1, pins>::init(sys); }
