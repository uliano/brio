// mcu: ch32v006k8 ch32v003f4
// A SEVEN-BIT FRAME'S PARITY BIT IS ITS BYTE'S BIT 7 (RM 14.2, the
// CH32V003's 12.2), and the receive engine's channel moves that byte whole
// into the ring: a port with a receive engine runs eight data bits, and a
// seven-bit format there must be REFUSED rather than hand the parity bit on
// as data.
#include "ch32v00x/dma.hpp"
#include "ch32v00x/platform.hpp"
#include "ch32v00x/usart.hpp"

inline constexpr brio::UartOptions seven{.format = {brio::UartBits::seven, brio::UartParity::even}};
using Ring = brio::Uart<1, brio::Ch32v00xPlatform<>, 64, 64, brio::NoDmaEngine, brio::DmaRxEngine<5>, 0, seven>;
void f() { (void)Ring::actual_baud(48'000'000); }
