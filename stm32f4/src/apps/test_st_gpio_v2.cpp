// test_st_gpio_v2 (stm32f4) - the suite of ST's GPIO port, version 2, on an
// STM32F4.
//
// The letters, what each judges and why no verdict depends on this chip are
// test/st/gpio_v2_suite.hpp; the driver under test is brio/st/gpio_v2.hpp
// through this family's table (brio/stm32f4/pin.hpp). This file states the pads
// and the vectors; the clock, the counter and the console are the family's desk
// (test/st/desk_stm32f4.hpp).
//
// THE WIRE AND THE FREE PADS, by board, from its table of wires
// (test/st/nets_stm32f4.hpp). The wire is one jumper, a net of two pads; the
// others are bare, or on a net whose other pads are released.
//
//                                   STM32F411CE     STM32F446RE
//                                   black pill      Nucleo-64
//   the jumper                      PA4 - PB12      PA10 - PC10
//   the set                         PA2, PA3        PC1 to PC3
//   a pin of 0 to 7, one of 8 to 15 PB0, PB8        PC4, PC8
//   the one letter k freezes        PA7             PC5
//
// The two discovery boards are not here: no net of theirs is free of the
// board's own resistors. The console is the family's desk's.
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
#include "../../../test/st/nets_stm32f4.hpp"

namespace {

using namespace brio;

struct Desk : Stm32f4Desk {
    using Chip = Stm32f4Gpio;
    using Sel = PinSel;
#if defined(STM32F411xE)
    static constexpr Sel near = Nets::near(Net::nss), far = Nets::far(Net::nss);
    static constexpr Sel low = Nets::bare('B', 0), high = Nets::bare('B', 8);
    static constexpr char group_port = 'A';
    static constexpr uint16_t group = (1u << Nets::near(Net::tx_rx).pin) | (1u << Nets::near(Net::rx_tx).pin);
    static constexpr Sel lock = Nets::far(Net::cts_rts);
#else
    static constexpr Sel near = Nets::near(Net::rx_tx), far = Nets::far(Net::rx_tx);
    static constexpr Sel low = Nets::bare('C', 4), high = Nets::bare('C', 8);
    static constexpr char group_port = 'C';
    static constexpr uint16_t group = Nets::bare_set('C', 1, 2, 3);
    static constexpr Sel lock = Nets::bare('C', 5);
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
    Nets::rest();
    Suite::letters();
    Desk::serve();
}
