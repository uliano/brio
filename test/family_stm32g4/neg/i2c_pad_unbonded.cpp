// I2C3's SDA on PC9 (AF8, DS12288 table 13) is a pad neither 48-pin
// package bonds (table 12): a host on it does not compile.
// mcu: stm32g474xx@ufqfpn48 stm32g474xx@lqfp48
// expect: does not bond this pad
#include "stm32g4/clock.hpp"
#include "stm32g4/i2c.hpp"
constexpr brio::I2cPins pins{.scl = {'A', 8, brio::PinFunction::af2}, .sda = {'C', 9, brio::PinFunction::af8}};
constexpr brio::Clock<brio::ClockSource::hsi, 16'000'000> sys;
bool f() { return brio::I2cHost<3, pins>::init(sys); }
