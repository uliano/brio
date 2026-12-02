// An SPI6 host on PLL2's Q output at 150 MHz: above DS14258 table 21's
// 125 MHz at VOS0 for the SPI's kernel clock, though inside the PLL's own
// window.
// mcu: stm32h562xx@64
#include "stm32h5/clock.hpp"
#include "stm32h5/spi.hpp"
using SysClock = brio::Clock<brio::ClockSource::pll_hse, 250'000'000, 8'000'000, brio::HseMode::crystal,
                             brio::PllOutputs{.pll2_q = 150'000'000}>;
constexpr brio::SpiPins p{.sck = {'A', 5, brio::PinFunction::af8}, .miso = {'A', 6, brio::PinFunction::af8},
                          .mosi = {'A', 7, brio::PinFunction::af8}};
using H = brio::SpiHost<6, p, brio::NoDmaEngine, brio::NoDmaEngine, brio::SpiKernel::pll2_q>;
bool f() { return H::init(SysClock{}); }
