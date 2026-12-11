// mcu: avr128db48 avr64ea48
// 0x78 is the first byte of a 10-bit address, outside 0x08..0x77
// (util/i2c_bus.hpp): the driver refuses it at compile time.
#include "avrxt/platform.hpp"
#include "avrxt/twi.hpp"
#include "devices/eeprom24.hpp"
#include "util/i2c_bus.hpp"
using namespace brio;
using Bus = I2cBus<I2cHost<0>, AvrPlatform>;
struct D {
    using Part = Cat24c256;
    static constexpr uint8_t address = 0x78;
};
using E = Eeprom24<D, Bus>;
uint32_t f() { return E::bytes; }
