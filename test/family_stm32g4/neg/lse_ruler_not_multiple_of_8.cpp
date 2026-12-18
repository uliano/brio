// The capture counts every eighth LSE edge: a count of periods that is not
// a multiple of eight is refused.
// mcu: stm32g474xx
// expect: a multiple of eight
#include "stm32g4/clock.hpp"
void f() { (void)brio::LseRuler::cycles_over<1004>(); }
