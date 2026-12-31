// mcu: ch32v203f6 ch32v203f8 ch32v203g6 ch32v203g8 ch32v203k6 ch32v203k8 ch32v203c6 ch32v203c8 ch32v203rb ch32v303cb ch32v303rb ch32v303rc ch32v303vc
// The block source's run is its two buffers, one after the other: a run of an
// odd number of elements is not two of a length.
#include "ch32vx03/dma.hpp"

volatile uint16_t run[9];
void f() { (void)brio::DmaPingPongEngine<1, 1>::start(run); }
