// A Uart on PLL2's Q output under a Clock type that does not ask for it:
// refused at init(), where the clock type says the output is worth 0 (the
// port would be dead).
// mcu: stm32h562xx
#include "stm32h5/clock.hpp"
#include "stm32h5/usart.hpp"
using SysClock = brio::Clock<brio::ClockSource::pll_hse, 250'000'000, 8'000'000>;
constexpr brio::UartPins p{.tx = {'A', 9, brio::PinFunction::af7}, .rx = {'A', 10, brio::PinFunction::af7}};
constexpr brio::UartOptions o{.kernel_clock = brio::UsartClock::pll2_q};
using Bad = brio::Uart<1, p, 64, 256, brio::NoDmaEngine, brio::NoDmaEngine, o>;
bool f() { return Bad::init(SysClock{}, 115200); }
