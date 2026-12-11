// mcu: avr128db48 avr64ea48
// A 24LC256 takes 400 kHz at most (DS20001203W, Table 1-2 parameter 1): the
// driver refuses 1 MHz at compile time, read by the speed's spelling.
#include "avrxt/platform.hpp"
#include "avrxt/twi.hpp"
#include "devices/eeprom24.hpp"
#include "util/i2c_bus.hpp"
using namespace brio;
using Bus = I2cBus<I2cHost<0>, AvrPlatform>;
struct D {
    using Part = Mchp24lc256;
    static constexpr uint8_t address = 0x50;
};
using E = Eeprom24<D, Bus, {.speed = I2cSpeed::fast_plus_1m}>;
uint32_t f() { return E::bytes; }
