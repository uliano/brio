// The clock task runs neither PLL2 nor PLL3: an RS-485 task on their
// kernel clock is refused like a Uart (the alias's requirement).
// mcu: stm32h562xx
#include "stm32h5/usart.hpp"
constexpr brio::UartPins p{.tx = {'A', 2, brio::PinFunction::af7}, .rx = {'A', 3, brio::PinFunction::af7}};
constexpr brio::UartOptions o{.kernel_clock = brio::UsartClock::pll2_q};
using Bad = brio::Rs485<2, p, brio::PinSel{'A', 1, brio::PinFunction::af7}, 0, 0, 64, 256, o>;
void f() { (void)Bad::isr(); }
