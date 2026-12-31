// The regular data register is 16 bits wide: a ring of bytes would keep half
// of every datum.
// mcu: stm32f429xx stm32f446xx stm32f411xe
// expect: ADC_DR's datum is 16 bits
#include "stm32f4/adc.hpp"
#include "stm32f4/dma.hpp"
using namespace brio;
uint8_t ring[8];
bool f() { return Adc<1>::claim_stream<DmaRxEngine<2, 0, 0, uint8_t>>(ring); }
