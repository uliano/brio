// One GPDMA channel cannot carry both DAC channels' requests: the second
// claim names a second owner for the slot.
// mcu: stm32h562xx
#include "stm32h5/dac.hpp"
#include "stm32h5/dma.hpp"
alignas(4) const uint32_t t[4] = {};
void f() {
    using E = brio::DmaLoopEngine<1, 2, uint32_t>;
    (void)brio::Dac::claim_stream<0, E>(t);
    (void)brio::Dac::claim_stream<1, E>(t);
}
