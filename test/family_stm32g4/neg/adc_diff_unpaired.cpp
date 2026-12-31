// The negative input of a channel is the next channel's pad: PA0 (channel 1)
// with PA2 is no pair.
// mcu: stm32g474xx
// expect: does not pair these pads
#include "stm32g4/adc.hpp"
void f() { brio::AnalogDiff<brio::Pin<'A', 0>, brio::Pin<'A', 2>>::claim(); }
