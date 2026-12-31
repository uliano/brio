// PA4 is ADC2's channel 17 (DS12288 table 12): another number for it is
// refused where the map was read.
// mcu: stm32g474xx
// expect: gives this pad another channel
#include "stm32g4/adc.hpp"
void f() { brio::AnalogIn<brio::Pin<'A', 4>, 4>::claim(); }
