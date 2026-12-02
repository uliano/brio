// The H503's GPDMA (RM0492) and the H5Ex/H5Fx's were not read: their
// channel classes and request map are unknown, so a channel is refused.
// mcu: stm32h503xx stm32h5e4xx stm32h5f5xx
#include "stm32h5/dma.hpp"
void f() { (void)brio::DmaChannel<1, 0>::enabled(); }
