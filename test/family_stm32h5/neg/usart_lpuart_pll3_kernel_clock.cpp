// An LPUART task on PLL3's Q output under a Clock type that runs PLL3 for
// another output only: refused at init() (the Q output is worth 0).
// mcu: stm32h562xx
#include "stm32h5/clock.hpp"
#include "stm32h5/usart.hpp"
using SysClock = brio::Clock<brio::ClockSource::pll_hse, 250'000'000, 8'000'000, brio::HseMode::crystal,
                             brio::PllOutputs{.pll3_r = 50'000'000}>;
constexpr brio::UartPins p{.tx = {'A', 2, brio::PinFunction::af8}, .rx = {'A', 3, brio::PinFunction::af8}};
constexpr brio::UartOptions o{.kernel_clock = brio::UsartClock::pll3_q};
using Bad = brio::LpUart<1, p, 64, 256, brio::NoDmaEngine, brio::NoDmaEngine, o>;
bool f() { return Bad::init(SysClock{}, 115200); }
