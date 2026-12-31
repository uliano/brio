// test_st_rng_v1 (stm32g4) - the suite of ST's random number generator,
// version 1, on an STM32G4.
//
// The letters, what each judges and why no verdict depends on this chip are
// test/st/rng_v1_suite.hpp; the driver under test is brio/st/rng_v1.hpp
// through this family's table (brio/stm32g4/rng.hpp). The clock, the counter
// and the console are the family's desk (test/st/desk_stm32g4.hpp).
//
// NOTHING TO WIRE. The two letters that stage an error skip themselves: the
// RNG clock is the HSI48, for which this family's only other source is off,
// and no software makes the noise source fail.
//
// build: boards = g474ce
// build: monitor_speed = 115200

#include <stdint.h>

#include "../../../test/st/desk_stm32g4.hpp"
#include "../../../test/st/rng_v1_suite.hpp"
#include "stm32g4/rng.hpp"

namespace {

struct Desk : brio::Stm32g4Desk {
    using Chip = brio::Stm32g4Rng;
};
using Suite = brio::RngV1Suite<Desk>;

} // namespace

extern "C" void USART2_IRQHandler() { (void)Desk::Console::isr(); }
extern "C" void RNG_IRQHandler() { Suite::isr(); }
extern "C" void SysTick_Handler() { brio::Ticker::tick(); }

int main() {
    Desk::begin("test_st_rng_v1 - ST's random number generator, version 1, on an STM32G4");
    Suite::letters();
    Desk::serve();
}
