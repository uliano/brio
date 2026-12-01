// The HSI kernel clock's rate is the clock type's (HSIDIV, which the clock
// task sets): a baud verb handed a rate alone has no answer for it and
// does not compile; the clock-tag form does.
// mcu: stm32h562xx
#include "stm32h5/usart.hpp"
constexpr brio::UartPins p{.tx = {'A', 2, brio::PinFunction::af7}, .rx = {'A', 3, brio::PinFunction::af7}};
constexpr brio::UartOptions o{.kernel_clock = brio::UsartClock::hsi};
using Link = brio::Uart<2, p, 64, 256, brio::NoDmaEngine, brio::NoDmaEngine, o>;
bool f() { return Link::can_baud(64'000'000u, 115200u); }
