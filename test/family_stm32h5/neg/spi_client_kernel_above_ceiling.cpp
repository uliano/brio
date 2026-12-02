// A client of SPI6 on its bus clock under a 250 MHz clock task: 250 MHz of
// kernel clock against DS14258 table 21's 125 MHz at VOS0, refused as the
// host's is.
// mcu: stm32h562xx@64
#include "stm32h5/clock.hpp"
#include "stm32h5/spi.hpp"
constexpr brio::SpiPins pins{.sck = {'A', 5, brio::PinFunction::af8},
                             .mosi = {'A', 7, brio::PinFunction::af8},
                             .nss = {'A', 4, brio::PinFunction::af8}};
using C = brio::SpiClient<6, pins, brio::SpiKernel::pclk>;
void f() { (void)C::init(brio::Clock<brio::ClockSource::pll_hse, 250'000'000, 8'000'000>{}); }
