// mcu: ch32v203f6 ch32v203f8 ch32v203g6 ch32v203g8 ch32v203k6 ch32v203k8 ch32v203c6 ch32v203c8 ch32v203rb ch32v303cb ch32v303rb ch32v303rc ch32v303vc
// A ring's element is the beat: a binding to a byte register cannot fill a
// ring of half-words.
#include "ch32vx03/dma.hpp"

uint16_t ring[16];
void f(volatile void* data) { (void)brio::DmaRxEngine<1, 6, uint8_t>::arm(data, ring); }
