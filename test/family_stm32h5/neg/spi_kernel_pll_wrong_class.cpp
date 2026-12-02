// PLL2's Q output is SPI4..6's, not SPI1's (RM0481 11.8.42): refused.
// mcu: stm32h562xx@64
#include "stm32h5/clock.hpp"
#include "stm32h5/spi.hpp"
constexpr brio::SpiPins p{.sck = {'A', 5, brio::PinFunction::af5}, .miso = {'A', 6, brio::PinFunction::af5},
                          .mosi = {'A', 7, brio::PinFunction::af5}};
using H = brio::SpiHost<1, p, brio::NoDmaEngine, brio::NoDmaEngine, brio::SpiKernel::pll2_q>;
uint8_t f() { return H::status(); }
