// The clock task runs neither PLL2 nor PLL3: an LPUART task on their
// kernel clock is refused (the alias's requirement).
// mcu: stm32h562xx
#include "stm32h5/usart.hpp"
constexpr brio::UartPins p{.tx = {'A', 2, brio::PinFunction::af8}, .rx = {'A', 3, brio::PinFunction::af8}};
constexpr brio::UartOptions o{.kernel_clock = brio::UsartClock::pll3_q};
using Bad = brio::LpUart<1, p, 64, 256, brio::NoDmaEngine, brio::NoDmaEngine, o>;
void f() { (void)Bad::isr(); }
