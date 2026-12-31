// test_st_crc_v1 (stm32f4) - the suite of ST's CRC calculation unit,
// version 1, on an STM32F4.
//
// The letters, what each judges and why no verdict depends on this chip are
// test/st/crc_v1_suite.hpp; the driver under test is brio/st/crc_v1.hpp
// through this family's table (brio/stm32f4/crc.hpp). The clock, the counter
// and the console are the family's desk (test/st/desk_stm32f4.hpp).
//
// NOTHING TO WIRE: the unit has no pad.
//
// build: boards = f429zi,f446re,f411ce,f469ni
// build: monitor_speed = 115200

#include <stdint.h>

#include "../../../test/st/desk_stm32f4.hpp"
#include "../../../test/st/crc_v1_suite.hpp"
#include "stm32f4/crc.hpp"

namespace {

struct Desk : brio::Stm32f4Desk {
    using Chip = brio::Stm32f4Crc;
};
using Suite = brio::CrcV1Suite<Desk>;

} // namespace

#if defined(STM32F411xE) || defined(STM32F429xx)
extern "C" void USART1_IRQHandler() { (void)Desk::Console::isr(); }
#elif defined(STM32F469xx)
extern "C" void USART3_IRQHandler() { (void)Desk::Console::isr(); }
#else
extern "C" void USART2_IRQHandler() { (void)Desk::Console::isr(); }
#endif
extern "C" void SysTick_Handler() { brio::Ticker::tick(); }

int main() {
    Desk::begin("test_st_crc_v1 - ST's CRC calculation unit, version 1, on an STM32F4");
    Suite::letters();
    Desk::serve();
}
