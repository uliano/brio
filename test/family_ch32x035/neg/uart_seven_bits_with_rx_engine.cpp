// mcu: ch32x035r8 ch32x035c8 ch32x035g8u ch32x035g8r ch32x035f8 ch32x035f7 ch32x033f8
// A SEVEN-BIT FRAME'S PARITY BIT IS ITS BYTE'S BIT 7 (RM 14.2), and the
// receive engine's channel moves that byte whole into the ring: a port with
// a receive engine runs eight data bits, and a seven-bit format there must
// be REFUSED rather than hand the parity bit on as data.
#include "ch32x035/clock.hpp"
#include "ch32x035/dma.hpp"
#include "ch32x035/platform.hpp"
#include "ch32x035/usart.hpp"

using Clk = brio::Clock<brio::ClockSource::internal, 48'000'000>;
using Ring = brio::Uart<2, brio::Ch32x035Platform<>, 64, 64,
                        brio::UartFormat{brio::UartBits::seven, brio::UartParity::even}, brio::NoDmaEngine,
                        brio::DmaRxEngine<brio::usart_dma_rx_channel(2)>>;
void f() { (void)Ring::init(Clk{}, 115200); }
