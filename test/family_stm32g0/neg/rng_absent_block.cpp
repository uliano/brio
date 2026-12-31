// RM0444 ch. 19 is the STM32G041's, G061's, G081's and G0C1's: the other
// parts' headers declare no RNG_BASE, and the resource does not exist there
// rather than answering false.
// mcu: stm32g071xx stm32g0b1xx stm32g031xx
#include "stm32g0/rng.hpp"
void f() { (void)brio::Rng::ready(); }
