// test_st_crc_v3 (stm32g4) - the suite of ST's CRC calculation unit,
// version 3, on an STM32G4.
//
// The letters, what each judges and why no verdict depends on this chip are
// test/st/crc_v3_suite.hpp; the driver under test is brio/st/crc_v3.hpp
// through this family's table (brio/stm32g4/crc.hpp). The clock, the counter
// and the console are the family's desk (test/st/desk_stm32g4.hpp).
//
// NOTHING TO WIRE: the unit has no pad. The letter of the byte and half-word
// swaps skips itself, for no STM32G4 has them, and so does the one of a DMA
// channel, for the family has no DMA driver.
//
// build: boards = g474ce
// build: monitor_speed = 115200

#include <stdint.h>

#include "../../../test/st/desk_stm32g4.hpp"
#include "../../../test/st/crc_v3_suite.hpp"
#include "stm32g4/crc.hpp"

namespace {

struct Desk : brio::Stm32g4Desk {
    using Chip = brio::Stm32g4Crc;
};
using Suite = brio::CrcV3Suite<Desk>;

} // namespace

extern "C" void USART2_IRQHandler() { (void)Desk::Console::isr(); }
extern "C" void SysTick_Handler() { brio::Ticker::tick(); }

int main() {
    Desk::begin("test_st_crc_v3 - ST's CRC calculation unit, version 3, on an STM32G4");
    Suite::letters();
    Desk::serve();
}
