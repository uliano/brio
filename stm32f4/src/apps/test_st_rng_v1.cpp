// test_st_rng_v1 (stm32f4) - the suite of ST's random number generator,
// version 1, on an STM32F4 that carries one.
//
// The letters, what each judges and why no verdict depends on this chip are
// test/st/rng_v1_suite.hpp; the driver under test is brio/st/rng_v1.hpp
// through this family's table (brio/stm32f4/rng.hpp). The clock, the counter
// and the console are the family's desk (test/st/desk_stm32f4.hpp).
//
// NOTHING TO WIRE. The two letters that stage an error skip themselves: the
// RNG clock is the main PLL's Q output, which the core's own clock comes
// from, and no software makes the noise source fail.
//
// The vector is the one the generator shares with the hash processor on the
// parts that have both.
//
// build: boards = f429zi,f469ni
// build: monitor_speed = 115200

#include <stdint.h>

#include "../../../test/st/desk_stm32f4.hpp"
#include "../../../test/st/rng_v1_suite.hpp"
#include "stm32f4/rng.hpp"

namespace {

struct Desk : brio::Stm32f4Desk {
    using Chip = brio::Stm32f4Rng;
};
using Suite = brio::RngV1Suite<Desk>;

} // namespace

#if defined(STM32F429xx)
extern "C" void USART1_IRQHandler() { (void)Desk::Console::isr(); }
#else
extern "C" void USART3_IRQHandler() { (void)Desk::Console::isr(); }
#endif
extern "C" void HASH_RNG_IRQHandler() { Suite::isr(); }
extern "C" void SysTick_Handler() { brio::Ticker::tick(); }

int main() {
    Desk::begin("test_st_rng_v1 - ST's random number generator, version 1, on an STM32F4");
    Suite::letters();
    Desk::serve();
}
