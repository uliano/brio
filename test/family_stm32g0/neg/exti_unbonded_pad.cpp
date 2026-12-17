// mcu: stm32g0b1xx@48
// The LQFP48 bonds no PC4: its EXTI line cannot be reached through it.
// expect: the build's package does not bond this pad
#include "stm32g0/exti.hpp"
using namespace brio;
void f() { (void)ExtInt<Pin<'C', 4>>::claim(); }
