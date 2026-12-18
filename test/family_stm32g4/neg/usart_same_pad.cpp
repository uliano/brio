// TX and RX on one pad is refused.
// mcu: stm32g474xx
// expect: TX and RX cannot be the same pad
#include "stm32g4/clock.hpp"
#include "stm32g4/usart.hpp"
constexpr brio::Clock<brio::ClockSource::hsi, 16'000'000> sys;
constexpr brio::UartPins pins{.tx = {'A', 2, brio::PinFunction::af7}, .rx = {'A', 2, brio::PinFunction::af7}};
void f() { (void)brio::Uart<2, pins>::init(sys, 115200); }
