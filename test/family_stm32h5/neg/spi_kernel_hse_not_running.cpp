// The HSE as SPI6's kernel clock while the clock task runs from the HSI:
// the clock task turns the HSE off (stm32h5/clock.hpp, step 9).
// mcu: stm32h562xx@64
#include "stm32h5/clock.hpp"
#include "stm32h5/spi.hpp"
constexpr brio::SpiPins pins{.sck = {'A', 5, brio::PinFunction::af8},
                             .miso = {'A', 6, brio::PinFunction::af8},
                             .mosi = {'A', 7, brio::PinFunction::af8}};
using H = brio::SpiHost<6, pins, brio::NoDmaEngine, brio::NoDmaEngine, brio::SpiKernel::hse>;
void f() { (void)H::init(brio::Clock<brio::ClockSource::pll_hsi, 200'000'000>{}); }
