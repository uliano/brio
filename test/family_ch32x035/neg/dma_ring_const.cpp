// mcu: ch32x035r8 ch32x035c8 ch32x035g8u ch32x035g8r ch32x035f8 ch32x035f7 ch32x033f8
// A ring is memory the channel writes: one in the flash is refused.
#include "ch32x035/dma.hpp"

const uint8_t ring[16]{};
void f(volatile void* data) { (void)brio::DmaRxEngine<6>::arm_ring(data, ring); }
