// A GPDMA has eight channels, 0 to 7 (RM0481 16.3.2).
// mcu: stm32h562xx
#include "stm32h5/dma.hpp"
void f() { (void)brio::DmaChannel<1, 8>::enabled(); }
