// An RS-485 task on PLL2's Q output under a Clock type that does not ask
// for it: refused at init() like a Uart.
// mcu: stm32h562xx
#include "stm32h5/clock.hpp"
#include "stm32h5/usart.hpp"
using SysClock = brio::Clock<brio::ClockSource::hsi, 64'000'000>;
constexpr brio::UartPins p{.tx = {'A', 2, brio::PinFunction::af7}, .rx = {'A', 3, brio::PinFunction::af7}};
constexpr brio::UartOptions o{.kernel_clock = brio::UsartClock::pll2_q};
using Bad = brio::Rs485<2, p, brio::PinSel{'A', 1, brio::PinFunction::af7}, 0, 0, 64, 256, o>;
bool f() { return Bad::init(SysClock{}, 115200); }
