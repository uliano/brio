// 19.4.3: even polynomials are not supported - the compile-time twin refuses one.
// mcu: stm32h562xx stm32h503xx
#include "stm32h5/crc.hpp"
void f() { (void)brio::Crc::configure<brio::CrcConfig{.polynomial = 0x1020u, .size = brio::CrcWidth::w16}>(); }
