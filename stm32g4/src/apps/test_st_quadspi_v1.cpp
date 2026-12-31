// test_st_quadspi_v1 (stm32g4) - the suite of ST's Quad-SPI interface, version
// 1, on an STM32G4.
//
// The letters, what each judges and why no verdict depends on this chip are
// test/st/quadspi_v1_suite.hpp; the driver under test is brio/st/quadspi_v1.hpp
// through this family's table (brio/stm32g4/quadspi.hpp). This file states the
// pads and the vectors; the clock, the counter and the console are the family's
// desk (test/st/desk_stm32g4.hpp).
//
// THE PADS, with nothing connected to them: CLK PB10, NCS PB11, IO0 PB1, IO1
// PB0, IO2 PA7, IO3 PA6. In a pair PA6 and PA7 are SPI1's wires to the other
// board, and this suite drives them: take the two off, or hold that board in
// reset, its pads inputs, before the run. The board has no serial flash, so
// the letters that need one (r to u) are not there, and the console says so.
//
// Letter a judges what the registers held when the program started, so the
// board is reset, not only restarted by a debugger, before it.
//
// build: boards = g474ce
// build: monitor_speed = 115200

#include <stdint.h>

#include "../../../test/st/desk_stm32g4.hpp"
#include "../../../test/st/quadspi_v1_suite.hpp"
#include "stm32g4/quadspi.hpp"

namespace {

using namespace brio;

struct Desk : Stm32g4Desk {
    using Chip = Stm32g4Quadspi;
    static constexpr PinSel clk{'B', 10, PinFunction::af10}, ncs{'B', 11, PinFunction::af10};
    static constexpr PinSel io0{'B', 1, PinFunction::af10}, io1{'B', 0, PinFunction::af10},
        io2{'A', 7, PinFunction::af10}, io3{'A', 6, PinFunction::af10};
    static constexpr PinPull pull_up = PinPull::up, pull_down = PinPull::down;
    static constexpr PinSpeed speed = PinSpeed::very_high;

    static constexpr bool has_flash = false;

    static uint8_t load8(const volatile uint8_t* at) { return *at; }
    static uint16_t load16(const volatile uint8_t* at) { return *reinterpret_cast<const volatile uint16_t*>(at); }
    static uint32_t load32(const volatile uint8_t* at) { return *reinterpret_cast<const volatile uint32_t*>(at); }
};

using Suite = QuadspiV1Suite<Desk>;

} // namespace

extern "C" void USART2_IRQHandler() { (void)Desk::Console::isr(); }
extern "C" void SysTick_Handler() { brio::Ticker::tick(); }
extern "C" void QUADSPI_IRQHandler() { Suite::isr(); }

int main() {
    Suite::note_reset();
    Desk::begin("test_st_quadspi_v1 - ST's Quad-SPI, version 1, on an STM32G4");
    Suite::letters();
    Desk::serve();
}
