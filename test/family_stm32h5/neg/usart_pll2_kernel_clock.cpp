// The clock task runs neither PLL2 nor PLL3: a task on their kernel clock
// is refused.
// mcu: stm32h562xx
#include "stm32h5/usart.hpp"
constexpr brio::UartPins p{.tx = {'A', 9, brio::PinFunction::af7}, .rx = {'A', 10, brio::PinFunction::af7}};
constexpr brio::UartOptions o{.kernel_clock = brio::UsartClock::pll2_q};
using Bad = brio::Uart<1, p, 64, 256, brio::NoDmaEngine, brio::NoDmaEngine, o>;
void f() { (void)Bad::isr(); }
