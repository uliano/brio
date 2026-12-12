// mcu: ch32v203f6 ch32v203f8 ch32v203g6 ch32v203g8 ch32v203k6 ch32v203k8 ch32v203c6 ch32v203c8 ch32v203rb ch32v303cb ch32v303rb ch32v303rc ch32v303vc
// A SEVEN-BIT FRAME'S PARITY BIT IS ITS BYTE'S BIT 7 (RM 18.2), and the
// receive engine's channel moves that byte whole into the ring: a port with
// a receive engine runs eight data bits, and a seven-bit format there must
// be REFUSED rather than hand the parity bit on as data.
#include "ch32vx03/dma.hpp"
#include "ch32vx03/platform.hpp"
#include "ch32vx03/usart.hpp"

using Ring = brio::Uart<2, brio::Ch32vx03Platform<>, 64, 64,
                        brio::UartFormat{brio::UartBits::seven, brio::UartParity::even}, brio::NoDmaEngine,
                        brio::DmaRxEngine<1, 6>>;
void f() { (void)Ring::baud(); }
