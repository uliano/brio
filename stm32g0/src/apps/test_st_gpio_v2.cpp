// test_st_gpio_v2 (stm32g0) - the suite of ST's GPIO port, version 2, on an
// STM32G0.
//
// The letters, what each judges and why no verdict depends on this chip are
// test/st/gpio_v2_suite.hpp; the driver under test is brio/st/gpio_v2.hpp
// through this family's table (brio/stm32g0/pin.hpp). This file states the pads
// and the vectors; the clock, the counter and the console are the family's desk
// (test/st/desk_stm32g0.hpp).
//
// THE WIRE. One jumper, PB1 to PB2, with nothing else on it.
//
// THE FREE PADS, with nothing connected: PA4 to PA7 (the set), PA0 and PB13 (a
// pin of 0 to 7 and one of 8 to 15), PA1 (the one letter k freezes). The
// console is USART2 on PA2 (TX) and PA3 (RX). None of these is a pad with a
// wire to the board this one is paired with: PA8, PA9, PA10, PA15, PB3, PB4,
// PB5, PB8 and PB9.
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

namespace {

using namespace brio;

struct Desk : Stm32g0Desk {
    using Chip = Stm32g0Gpio;
    using Sel = PinSel;
    static constexpr Sel near{'B', 1}, far{'B', 2};
    static constexpr Sel low{'A', 0}, high{'B', 13};
    static constexpr char group_port = 'A';
    static constexpr uint16_t group = 0x00F0;
    static constexpr Sel lock{'A', 1};
};

using Suite = GpioV2Suite<Desk>;

} // namespace

extern "C" void BRIO_STM32G0_USART2_HANDLER() { (void)Desk::Console::isr(); }
extern "C" void SysTick_Handler() { brio::Ticker::tick(); }

int main() {
    Suite::note_reset();
    Desk::begin("test_st_gpio_v2 - ST's GPIO, version 2, on an STM32G0");
    Suite::letters();
    Desk::serve();
}
