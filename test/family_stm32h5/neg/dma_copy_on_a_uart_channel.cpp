// One owner a channel (docs/design/dma.md): a copy engine on the channel
// the console's receive engine claimed does not compile.
// mcu: stm32h562xx
#include "stm32h5/clock.hpp"
#include "stm32h5/dma.hpp"
#include "stm32h5/usart.hpp"
using Clk = brio::Clock<brio::ClockSource::pll_hse, 250'000'000, 8'000'000>;
constexpr brio::UartPins pins{.tx = {'A', 9, brio::PinFunction::af7}, .rx = {'A', 10, brio::PinFunction::af7}};
using Serial = brio::Uart<1, pins, 64, 64, brio::DmaTxEngine<1, 0>, brio::DmaRxEngine<1, 1>>;
void f() {
    (void)Serial::init(Clk{}, 115200);
    brio::DmaCopyEngine<1, 1>::arm();
}
