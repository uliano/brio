// The two engine slots are not interchangeable: a transmit engine in the
// receive slot, on the very stream the receive request arrives at, has no
// ring to run and no count to give, and is refused.
// mcu: stm32f429xx stm32f446xx
#include "stm32f4/dma.hpp"
#include "stm32f4/usart.hpp"
using namespace brio;
constexpr UartPins pins{.tx = {'A', 9, PinFunction::af7}, .rx = {'A', 10, PinFunction::af7}};
using U = Uart<1, pins, 64, 256, NoDmaEngine, DmaTxEngine<2, 2, 4>>;
void f() { (void)U::init(Clock<ClockSource::hsi, 16'000'000>{}, 9600); }
