// A task spelled over the IP's template directly, past the family's
// aliases, on PLL3's kernel clock: refused at init(), where the clock
// type says the clock is worth 0 (the port would be dead).
// mcu: stm32h562xx
#include "stm32h5/clock.hpp"
#include "stm32h5/usart.hpp"
using SysClock = brio::Clock<brio::ClockSource::hsi, 32'000'000>;
constexpr brio::UartPins p{.tx = {'A', 2, brio::PinFunction::af7}, .rx = {'A', 3, brio::PinFunction::af7}};
constexpr brio::UartOptions o{.kernel_clock = brio::UsartClock::pll3_q};
using Bad = brio::UsartV4Uart<brio::Usart<2>, p, 64, 256, brio::NoDmaEngine, brio::NoDmaEngine, o, brio::InFlash>;
bool f() { return Bad::init(SysClock{}, 115200); }
