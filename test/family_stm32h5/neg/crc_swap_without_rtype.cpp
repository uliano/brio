// 19.3: the byte and half-word swaps (RTYPE) exist only on the H543/H553.
// mcu: stm32h562xx stm32h523xx stm32h573xx
#include "stm32h5/crc.hpp"
void f() { (void)brio::Crc::configure<brio::CrcConfig{.swap_in = brio::CrcSwap::bytes}>(); }
