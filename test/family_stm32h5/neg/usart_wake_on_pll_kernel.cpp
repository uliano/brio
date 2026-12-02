// A Uart that wakes the core from Stop on PLL2's Q output, which stops in
// Stop with every PLL (RM0481 11.4.9): refused (survives_stop). On this
// family no instance states its wake line, so the wake's own refusal
// fires beside it.
// mcu: stm32h562xx
#include "stm32h5/clock.hpp"
#include "stm32h5/usart.hpp"
using SysClock = brio::Clock<brio::ClockSource::pll_hse, 250'000'000, 8'000'000, brio::HseMode::crystal,
                             brio::PllOutputs{.pll2_q = 50'000'000}>;
constexpr brio::UartPins p{.tx = {'A', 2, brio::PinFunction::af7}, .rx = {'A', 3, brio::PinFunction::af7}};
constexpr brio::UartOptions o{.kernel_clock = brio::UsartClock::pll2_q,
                              .wake_from_stop = brio::UsartWakeSource::receive_ready};
using Bad = brio::Uart<2, p, 64, 256, brio::NoDmaEngine, brio::NoDmaEngine, o>;
bool f() { return Bad::init(SysClock{}, 115200); }
