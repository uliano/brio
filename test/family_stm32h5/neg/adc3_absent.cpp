// ADC3 is the H543/553's alone (table 279): a third converter named on the
// H562 does not compile.
// mcu: stm32h562xx stm32h523xx
#include "stm32h5/adc.hpp"
void f() { (void)brio::Adc<3>::enabled(); }
