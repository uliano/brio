// The G411 and G414 headers declare no USART3.
// mcu: stm32g411xb stm32g414xx
// expect: no such USART instance
#include "stm32g4/clock.hpp"
#include "stm32g4/usart.hpp"
constexpr brio::Clock<brio::ClockSource::hsi, 16'000'000> sys;
constexpr brio::UartPins pins{.tx = {'B', 10, brio::PinFunction::af7}, .rx = {'B', 11, brio::PinFunction::af7}};
void f() { (void)brio::Uart<3, pins>::init(sys, 115200); }
