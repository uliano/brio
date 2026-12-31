// mcu: stm32g0b1xx stm32g071xx stm32g031xx
// Channel 13 is VREFINT's (RM0444 15.3.8): no pad reaches it, so a pad handed
// to it would read the band gap under the pad's name.
#include "stm32g0/adc.hpp"
#include "stm32g0/pin.hpp"
using Wrong = brio::AnalogIn<brio::Pin<'A', 4>, 13>;
static_assert(Wrong::channel == 13);
