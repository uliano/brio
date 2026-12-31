// ADC4 is the G473, G474, G483 and G484's: elsewhere the header declares
// none and the converter is refused.
// mcu: stm32g431xx stm32g471xx stm32g491xx
// expect: brio Adc: this part has no such converter
#include "stm32g4/adc.hpp"
void f() { (void)brio::Adc<4>::enabled(); }
