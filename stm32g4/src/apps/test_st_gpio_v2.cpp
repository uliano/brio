// test_st_gpio_v2 (stm32g4) - the suite of ST's GPIO port, version 2, on an
// STM32G4.
//
// The letters, what each judges and why no verdict depends on this chip are
// test/st/gpio_v2_suite.hpp; the driver under test is brio/st/gpio_v2.hpp
// through this family's table (brio/stm32g4/pin.hpp). This file states the pads
// and the vectors; the clock, the counter and the console are the family's desk
// (test/st/desk_stm32g4.hpp).
//
// THE WIRE is the net `rx_tx` of the board's table
// (test/st/nets_stm32g4.hpp), PB11 to PB6. The other nets may stay: no letter
// takes a pad of theirs.
//
// THE FREE PADS, bare by the same table: PB0 to PB2 (the set), PA7 and PA9 (a
// pin of 0 to 7 and one of 8 to 15), PB3 (the one letter k freezes).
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
#include "../../../test/st/nets_stm32g4.hpp"

namespace {

using namespace brio;

struct Desk : Stm32g4Desk {
    using Chip = Stm32g4Gpio;
    using Sel = PinSel;
    static constexpr Sel near = Nets::near(Net::rx_tx), far = Nets::far(Net::rx_tx);
    static constexpr Sel low = Nets::bare('A', 7), high = Nets::bare('A', 9);
    static constexpr char group_port = 'B';
    static constexpr uint16_t group = Nets::bare_set('B', 0, 1, 2);
    static constexpr Sel lock = Nets::bare('B', 3);
};

using Suite = GpioV2Suite<Desk>;

} // namespace

extern "C" void USART2_IRQHandler() { (void)Desk::Console::isr(); }
extern "C" void SysTick_Handler() { brio::Ticker::tick(); }

int main() {
    Suite::note_reset();
    Desk::begin("test_st_gpio_v2 - ST's GPIO, version 2, on an STM32G4");
    Nets::rest();
    Suite::letters();
    Desk::serve();
}
