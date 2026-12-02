// An SPI1 host on PLL2's P output under a Clock type that does not ask for
// it: refused at init(clock).
// mcu: stm32h562xx@64
#include "stm32h5/clock.hpp"
#include "stm32h5/spi.hpp"
using SysClock = brio::Clock<brio::ClockSource::pll_hse, 250'000'000, 8'000'000>;
constexpr brio::SpiPins p{.sck = {'A', 5, brio::PinFunction::af5}, .miso = {'A', 6, brio::PinFunction::af5},
                          .mosi = {'A', 7, brio::PinFunction::af5}};
using H = brio::SpiHost<1, p, brio::NoDmaEngine, brio::NoDmaEngine, brio::SpiKernel::pll2_p>;
bool f() { return H::init(SysClock{}); }
