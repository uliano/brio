// DMA2 stream 1 carries ADC3's request on channel 2 and never ADC1's: a ring
// bound to it would stay empty.
// mcu: stm32f429xx stm32f446xx stm32f411xe
// expect: brio Adc: this converter's DMA request is not on that engine's channel
#include "stm32f4/adc.hpp"
#include "stm32f4/dma.hpp"
using namespace brio;
uint16_t ring[8];
bool f() { return Adc<1>::claim_stream<DmaRxEngine<2, 1, 0, uint16_t>>(ring); }
