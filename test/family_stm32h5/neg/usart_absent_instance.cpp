// The H503 has USART1 to USART3 alone; the H523 class stops at USART6.
// mcu: stm32h503xx stm32h523xx
#include "stm32h5/usart.hpp"
void f() { brio::Usart<10>::bus_clock(true); }
