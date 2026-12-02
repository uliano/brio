// DS14258's map puts PA4 on channel 18: stating another channel for it is
// refused where the map was read.
// mcu: stm32h562xx stm32h562xx@64 stm32h563xx@100
#include "stm32h5/adc.hpp"
void f() { brio::AnalogIn<brio::Pin<'A', 4>, 4>::claim(); }
