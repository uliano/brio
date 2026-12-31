// test_st_quadspi_v1 (stm32f4) - the suite of ST's Quad-SPI interface, version
// 1, on an STM32F4.
//
// The letters, what each judges and why no verdict depends on this chip are
// test/st/quadspi_v1_suite.hpp; the driver under test is brio/st/quadspi_v1.hpp
// through this family's table (brio/stm32f4/quadspi.hpp). This file states the
// pads and the vectors; the clock, the counter and the console are the family's
// desk (test/st/desk_stm32f4.hpp).
//
// THE BOARD is the 32F469IDISCOVERY, whose serial flash (a Micron
// MT25QL128ABA, 16 MB) is soldered to the block's six pads: CLK PF10, NCS PB6
// with a 10 kOhm pull-up, IO0 PF8, IO1 PF9, IO2 PF7, IO3 PF6. No jumper.
//
// Letters s, t and u use the flash's last 4 KB, from FFF000h: s erases them once
// a run and writes a pattern, t and u write it only where it is not there. No
// other byte of the flash is touched.
//
// Letter a judges what the registers held when the program started, so the
// board is reset, not only restarted by a debugger, before it.
//
// build: boards = f469ni
// build: monitor_speed = 115200

#include <stdint.h>

#include "../../../test/st/desk_stm32f4.hpp"
#include "../../../test/st/quadspi_v1_suite.hpp"
#include "stm32f4/quadspi.hpp"

namespace {

using namespace brio;

struct Desk : Stm32f4Desk {
    using Chip = Stm32f4Quadspi;
    static constexpr PinSel clk{'F', 10, PinFunction::af9}, ncs{'B', 6, PinFunction::af10};
    static constexpr PinSel io0{'F', 8, PinFunction::af10}, io1{'F', 9, PinFunction::af10},
        io2{'F', 7, PinFunction::af9}, io3{'F', 6, PinFunction::af9};
    static constexpr PinPull pull_up = PinPull::up, pull_down = PinPull::down;
    static constexpr PinSpeed speed = PinSpeed::very_high;

    static constexpr bool has_flash = true;
    static constexpr uint32_t flash_bytes = 16u << 20;
    static constexpr uint32_t flash_region = flash_bytes - 4096u;
    static constexpr uint32_t flash_hz = 133'000'000, flash_read_hz = 54'000'000;
    static constexpr uint32_t flash_deselect_ns = 50;
    static constexpr uint32_t flash_erase_us = 400'000, flash_page_us = 1'800;
    static constexpr bool flash_ddr_known = false;

    static uint8_t load8(const volatile uint8_t* at) { return *at; }
    static uint16_t load16(const volatile uint8_t* at) { return *reinterpret_cast<const volatile uint16_t*>(at); }
    static uint32_t load32(const volatile uint8_t* at) { return *reinterpret_cast<const volatile uint32_t*>(at); }
};

using Suite = QuadspiV1Suite<Desk>;

} // namespace

extern "C" void USART3_IRQHandler() { (void)Desk::Console::isr(); }
extern "C" void SysTick_Handler() { brio::Ticker::tick(); }
extern "C" void QUADSPI_IRQHandler() { Suite::isr(); }

int main() {
    Suite::note_reset();
    Desk::begin("test_st_quadspi_v1 - ST's Quad-SPI, version 1, on an STM32F4");
    Suite::letters();
    Desk::serve();
}
