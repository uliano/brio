// RM0440 16.4.3: CRC_CR has no RTYPE bits, so no STM32G4 swaps the bytes or
// the half-words of a word, and a configuration that asks for it is refused.
// mcu: stm32g474xx stm32g431xx stm32g411xb
// expect: a swap needs a part with RTYPE
#include "stm32g4/crc.hpp"
void f() { (void)brio::Crc::configure<brio::CrcConfig{.swap_in = brio::CrcSwap::bytes}>(); }
