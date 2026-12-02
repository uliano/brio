// Every phase of the host is full duplex: a host with no MISO pad.
// mcu: stm32h562xx@64
#include "stm32h5/spi.hpp"
constexpr brio::SpiPins pins{.sck = {'A', 5, brio::PinFunction::af5}, .mosi = {'A', 7, brio::PinFunction::af5}};
void f() { (void)brio::SpiHost<1, pins>::status(); }
