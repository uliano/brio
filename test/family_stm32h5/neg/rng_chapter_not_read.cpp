// The H543/553 carry RM0481 chapter 37's generator, not written; the H503's
// and the H5Ex/H5Fx's manuals were not read: a use of Rng is refused.
// mcu: stm32h543xx stm32h553xx stm32h503xx stm32h5e5xx stm32h5f5xx
#include "stm32h5/rng.hpp"
void f() { (void)brio::Rng::ready(); }
