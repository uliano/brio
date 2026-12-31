// mcu: stm32g431xx stm32g411xb
// Table 328's fourth source of Input1 is COMP5, which only the parts with
// seven comparators have.
#include "stm32g4/lptim.hpp"
constexpr brio::LptimConfig cfg{.input1 = brio::LptimInput1::comp5_out};
void f() { (void)brio::Lptim<1>::configure<cfg>(); }
