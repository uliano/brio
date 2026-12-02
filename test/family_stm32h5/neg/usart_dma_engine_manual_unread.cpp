// A USART engine on a part whose GPDMA manual was not read (the H503's
// RM0492) is refused where the engine's channel is named.
// mcu: stm32h503xx
#include "stm32h5/clock.hpp"
#include "stm32h5/dma.hpp"
#include "stm32h5/usart.hpp"
constexpr brio::UartPins pins{.tx = {'A', 9, brio::PinFunction::af7}, .rx = {'A', 10, brio::PinFunction::af7}};
using Serial = brio::Uart<1, pins, 64, 64, brio::DmaTxEngine<1, 0>>;
void f() { (void)Serial::init(brio::Clock<brio::ClockSource::hsi, 32'000'000>{}, 115200); }
