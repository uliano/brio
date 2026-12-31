// mcu: ch32v006k8 ch32v003f4
// A copy engine named with a byte element moves bytes: a copy of words is
// refused.
#include "ch32v00x/dma.hpp"

void f(uint32_t* to, const uint32_t* from) { (void)brio::DmaCopyEngine<1, uint8_t>::copy(to, from, 8); }
