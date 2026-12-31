// test_st_gpio_v2 (stm32g4) - the suite of ST's GPIO port, version 2, on an
// STM32G4.
//
// The letters, what each judges and why no verdict depends on this chip are
// test/st/gpio_v2_suite.hpp; the driver under test is brio/st/gpio_v2.hpp
// through this family's table (brio/stm32g4/pin.hpp). This file states the pads
// and the vectors; the clock, the counter and the console are the family's desk
// (test/st/desk_stm32g4.hpp).
//
// THE WIRE. One jumper, PB5 to PB15, which is the MOSI of the SPI suite's four
// (test_st_spi_v3).
//
// THE FREE PADS, with nothing connected: PB0, PB1 and PB11 (the set), PA0 and
// PB10 (a pin of 0 to 7 and one of 8 to 15), PA1 (the one letter k freezes).
// The console is the board's (boards/g474ce/board.hpp).
//
// Letter a judges what the registers held when the program started, so the
// board is reset, not only restarted by a debugger, before it. Letter k
// freezes one pad until the next reset; run again, it judges what the lock
// holds and skips the key.
//
// build: boards = g474ce
// build: monitor_speed = 115200

#include <stdint.h>

#include "../../../test/st/desk_stm32g4.hpp"
#include "../../../test/st/gpio_v2_suite.hpp"

namespace {

using namespace brio;

struct Desk : Stm32g4Desk {
    using Chip = Stm32g4Gpio;
    using Sel = PinSel;
    static constexpr Sel near{'B', 5}, far{'B', 15};
    static constexpr Sel low{'A', 0}, high{'B', 10};
    static constexpr char group_port = 'B';
    static constexpr uint16_t group = 0x0803;
    static constexpr Sel lock{'A', 1};
};

using Suite = GpioV2Suite<Desk>;

} // namespace

extern "C" void USART2_IRQHandler() { (void)Desk::Console::isr(); }
extern "C" void SysTick_Handler() { brio::Ticker::tick(); }

int main() {
    Suite::note_reset();
    Desk::begin("test_st_gpio_v2 - ST's GPIO, version 2, on an STM32G4");
    Suite::letters();
    Desk::serve();
}
