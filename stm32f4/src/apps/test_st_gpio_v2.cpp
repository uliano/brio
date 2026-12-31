// test_st_gpio_v2 (stm32f4) - the suite of ST's GPIO port, version 2, on an
// STM32F4.
//
// The letters, what each judges and why no verdict depends on this chip are
// test/st/gpio_v2_suite.hpp; the driver under test is brio/st/gpio_v2.hpp
// through this family's table (brio/stm32f4/pin.hpp). This file states the pads
// and the vectors; the clock, the counter and the console are the family's desk
// (test/st/desk_stm32f4.hpp).
//
// THE WIRE AND THE FREE PADS, by board. The wire is one jumper with nothing
// else on it; the free pads have nothing connected.
//
//                                   STM32F411CE     STM32F446RE
//                                   black pill      Nucleo-64
//   the jumper                      PB5 - PB7       PC10 - PC12
//   the set                         PB0, PB1        PC0 to PC3
//   a pin of 0 to 7, one of 8 to 15 PA1, PB10       PC4, PC8
//   the one letter k freezes        PB6             PC5
//
// The black pill's are none of the pads with a wire to the board it is paired
// with: PA2, PA3, PA8, PB8, PB9 and PB12 to PB15. PA0 is its key.
//
// The two discovery boards are not here: their free pads are to be read off
// their schematics first. The console is the family's desk's.
//
// Letter a judges what the registers held when the program started, so the
// board is reset, not only restarted by a debugger, before it. Letter k
// freezes one pad until the next reset; run again, it judges what the lock
// holds and skips the key.
//
// build: boards = f411ce,f446re
// build: monitor_speed = 115200

#include <stdint.h>

#include "../../../test/st/desk_stm32f4.hpp"
#include "../../../test/st/gpio_v2_suite.hpp"

namespace {

using namespace brio;

struct Desk : Stm32f4Desk {
    using Chip = Stm32f4Gpio;
    using Sel = PinSel;
#if defined(STM32F411xE)
    static constexpr Sel near{'B', 5}, far{'B', 7};
    static constexpr Sel low{'A', 1}, high{'B', 10};
    static constexpr char group_port = 'B';
    static constexpr uint16_t group = 0x0003;
    static constexpr Sel lock{'B', 6};
#else
    static constexpr Sel near{'C', 10}, far{'C', 12};
    static constexpr Sel low{'C', 4}, high{'C', 8};
    static constexpr char group_port = 'C';
    static constexpr uint16_t group = 0x000F;
    static constexpr Sel lock{'C', 5};
#endif
};

using Suite = GpioV2Suite<Desk>;

} // namespace

#if defined(STM32F411xE)
extern "C" void USART1_IRQHandler() { (void)Desk::Console::isr(); }
#else
extern "C" void USART2_IRQHandler() { (void)Desk::Console::isr(); }
#endif
extern "C" void SysTick_Handler() { brio::Ticker::tick(); }

int main() {
    Suite::note_reset();
    Desk::begin("test_st_gpio_v2 - ST's GPIO, version 2, on an STM32F4");
    Suite::letters();
    Desk::serve();
}
