// SPI6 on its bus clock under a pack whose 100 MHz rate runs at VOS3,
// where DS14258 table 21 holds the kernel to 50 MHz: the check asked of
// every rate of the pack refuses it.
// mcu: stm32h562xx@64
// expect: at the scale of some rate of the pack
#include "stm32h5/clock.hpp"
#include "stm32h5/spi.hpp"
using namespace brio;
constexpr SpiPins pins{
    .sck = {'A', 5, PinFunction::af8},
    .miso = {'A', 6, PinFunction::af8},
    .mosi = {'A', 7, PinFunction::af8},
};
using Host = SpiHost<6, pins, NoDmaEngine, NoDmaEngine, SpiKernel::pclk>;
using Mid = Clock<ClockSource::pll_hse, 100'000'000, 8'000'000>;
using Low = Clock<ClockSource::hsi, 32'000'000>;
using Dyn = DynamicClock<Rates<Mid, Low>, Host>;
bool f() { return Host::init(Dyn{}, 1'000'000); }
