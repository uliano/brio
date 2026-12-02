// The DAC's holding registers take words (RM0481 30.7): a half-word engine
// is refused.
// mcu: stm32h562xx
#include "stm32h5/dac.hpp"
#include "stm32h5/dma.hpp"
alignas(4) const uint32_t t[4] = {};
void f() { (void)brio::Dac::claim_stream<0, brio::DmaLoopEngine<1, 2, uint16_t>>(t); }
