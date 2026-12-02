// A ring's lap is one block, and BNDT counts 65535 bytes at most (RM0481
// 16.8.12): a ring of 32768 half-words is refused.
// mcu: stm32h562xx
#include "stm32h5/dma.hpp"
uint16_t ring[32768];
void f(volatile void* reg) { brio::DmaRxEngine<1, 2, uint16_t>::arm(reg, 6u, ring); }
