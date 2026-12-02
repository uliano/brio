// A differential channel's pads are the data sheet's pair (INPx, INNx):
// PA4 with PA6 is no pair, and is refused.
// mcu: stm32h562xx stm32h563xx@100
#include "stm32h5/adc.hpp"
void f() { brio::AnalogDiff<brio::Pin<'A', 4>, brio::Pin<'A', 6>>::claim(); }
