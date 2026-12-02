// AFCNTR "must not be set, when the block is in slave mode" (RM0481
// 58.11.4): the checked configure refuses it at compile time.
// mcu: stm32h562xx@64
#include "stm32h5/spi.hpp"
void f() {
    (void)brio::Spi<1>::configure<brio::SpiConfig{.role = brio::SpiRole::client, .keep_outputs = true}>();
}
