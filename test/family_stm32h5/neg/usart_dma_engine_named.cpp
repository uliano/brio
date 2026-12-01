// No GPDMA engine exists yet: an engine slot that is not NoDmaEngine is
// refused (stm32h5/dma_engine.hpp).
// mcu: stm32h562xx
#include "stm32h5/usart.hpp"
struct FakeEngine {
    static constexpr bool present = true;
};
static_assert(brio::dma_engine_claim<FakeEngine, int>());
