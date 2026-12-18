// A Uart on the core's clock follows its rate: brought up under a
// DynamicClock whose users do not name it, it is REFUSED - it would keep
// the old baud after a switch.
// mcu: stm32g474xx stm32g431xx
// expect: does not list it among its Users
#include "stm32g4/clock.hpp"
#include "stm32g4/ticker.hpp"
#include "stm32g4/usart.hpp"
using namespace brio;
constexpr UartPins u2{.tx = {'A', 2, PinFunction::af7}, .rx = {'A', 3, PinFunction::af7}};
using Serial = Uart<2, u2>;
using Dyn = DynamicClock<Rates<Clock<ClockSource::hsi, 16'000'000>>, Ticker>;
bool f() { return Serial::init(Dyn{}, 115200); }
