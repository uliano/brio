// A channel moves one way: a Uart whose two engines name one channel is
// refused (uart_engines_distinct, st/usart_v4.hpp).
// mcu: stm32h562xx
#include "stm32h5/clock.hpp"
#include "stm32h5/dma.hpp"
#include "stm32h5/usart.hpp"
using Clk = brio::Clock<brio::ClockSource::pll_hse, 250'000'000, 8'000'000>;
constexpr brio::UartPins pins{.tx = {'A', 9, brio::PinFunction::af7}, .rx = {'A', 10, brio::PinFunction::af7}};
using Serial = brio::Uart<1, pins, 64, 64, brio::DmaTxEngine<1, 3>, brio::DmaRxEngine<1, 3>>;
void f() { (void)Serial::init(Clk{}, 115200); }
