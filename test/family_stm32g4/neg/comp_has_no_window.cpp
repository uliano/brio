// Version 2 of the block has no window: the field is not in its setting.
// mcu: stm32g474xx
// expect: window_input
#include "stm32g4/comp.hpp"
constexpr brio::CompConfig c{.window_input = true};
