// 2^20 LSE periods are 5.44e9 cycles at 170 MHz, past the 32-bit sum: the
// ruler refuses a count above 2^19 at compile time.
// mcu: stm32g474xx
// expect: at most 2^19 LSE periods
#include "stm32g4/clock.hpp"
void f() { (void)brio::LseRuler::cycles_over<(1u << 20)>(); }
