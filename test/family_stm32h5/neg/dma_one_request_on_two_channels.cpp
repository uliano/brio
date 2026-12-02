// One channel a request: 16.8.11's caution forbids one request on two
// channels that are ready at once, and nothing reports it; the ownership
// rule forbids it outright (util/dma_owner.hpp). USART3's transmit on
// GPDMA1's channel 0 through one Uart type and on channel 2 through another
// is one request on two slots, refused by dma_slot_of.
// mcu: stm32h562xx
#include "stm32h5/clock.hpp"
#include "stm32h5/dma.hpp"
#include "stm32h5/usart.hpp"
using Clk = brio::Clock<brio::ClockSource::pll_hse, 250'000'000, 8'000'000>;
constexpr brio::UartPins pins{.tx = {'B', 10, brio::PinFunction::af7}, .rx = {'C', 4, brio::PinFunction::af7}};
using First = brio::Uart<3, pins, 64, 64, brio::DmaTxEngine<1, 0>, brio::NoDmaEngine>;
using Second = brio::Uart<3, pins, 64, 64, brio::DmaTxEngine<1, 2>, brio::NoDmaEngine>;
void f() {
    (void)First::init(Clk{}, 115200);
    (void)Second::init(Clk{}, 115200);
}
