// test_st_gpio_v2 (stm32g0) - the suite of ST's GPIO port, version 2, on an
// STM32G0.
//
// The letters, what each judges and why no verdict depends on this chip are
// test/st/gpio_v2_suite.hpp; the driver under test is brio/st/gpio_v2.hpp
// through this family's table (brio/stm32g0/pin.hpp). This file states the pads
// and the vectors; the clock, the counter and the console are the family's desk
// (test/st/desk_stm32g0.hpp).
//
// THE WIRE is the net `rx_tx` of the board's table
// (test/st/nets_stm32g0.hpp), PB11 to PB6. The other nets may stay: no letter
// takes a pad of theirs.
//
// THE FREE PADS, bare by the same table: PB0 to PB2 (the set), PA5 and PA15 (a
// pin of 0 to 7 and one of 8 to 15), PD3 (the one letter k freezes). The
// console is USART2 on PA2 (TX) and PA3 (RX).
//
// Letter a judges what the registers held when the program started, so the
// board is reset, not only restarted by a debugger, before it. Letter k
// freezes one pad until the next reset; run again, it judges what the lock
// holds and skips the key.
//
// build: boards = g0b1cb
// build: monitor_speed = 115200

#include <stdint.h>

#include "../../../test/st/desk_stm32g0.hpp"
#include "../../../test/st/gpio_v2_suite.hpp"
#include "../../../test/st/nets_stm32g0.hpp"

namespace {

using namespace brio;

struct Desk : Stm32g0Desk {
    using Chip = Stm32g0Gpio;
    using Sel = PinSel;
    static constexpr Sel near = Nets::near(Net::rx_tx), far = Nets::far(Net::rx_tx);
    static constexpr Sel low = Nets::bare('A', 5), high = Nets::bare('A', 15);
    static constexpr char group_port = 'B';
    static constexpr uint16_t group = Nets::bare_set('B', 0, 1, 2);
    static constexpr Sel lock = Nets::bare('D', 3);
};

using Suite = GpioV2Suite<Desk>;

} // namespace

extern "C" void BRIO_STM32G0_USART2_HANDLER() { (void)Desk::Console::isr(); }
extern "C" void SysTick_Handler() { brio::Ticker::tick(); }

int main() {
    Suite::note_reset();
    Desk::begin("test_st_gpio_v2 - ST's GPIO, version 2, on an STM32G0");
    Nets::rest();
    Suite::letters();
    Desk::serve();
}
