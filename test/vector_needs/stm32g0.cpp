// test/vector_needs/stm32g0.cpp - the vector needs guard's fixture on the
// STM32G0 (test/vector_needs/CMakeLists.txt): a host with DMA engines, which
// enables SPI1's own line at init() and states in the image that the program
// must bind it (brio/stm32g0/spi.hpp, util/vector_need.hpp). The two
// channels' lines are bound in every build; SPI1's line only where
// VECTOR_NEEDS_BOUND is defined. Where VECTOR_NEEDS_LIBRARY is defined this
// is a library of the program's own and library_main.cpp holds main(). The
// engine_default form is not built here: this stratum's DMA engines state
// nothing yet (cli/check.py, NEEDS_SPI_ONLY). Built and linked, never run:
// the guard reads the images. SPI1 on PB3, PB4 and PB5 and DMA1 channels 1
// and 2 are on every part with a preset.

#include <stdint.h>

#include "stm32g0/clock.hpp"
#include "stm32g0/dma.hpp"
#include "stm32g0/spi.hpp"

namespace {

using SysClock = brio::Clock<brio::ClockSource::pll, 64'000'000>;
constexpr SysClock clock;
constexpr brio::SpiPins pins{.sck = {'B', 3, brio::PinFunction::af0},
                             .miso = {'B', 4, brio::PinFunction::af0},
                             .mosi = {'B', 5, brio::PinFunction::af0},
                             .nss = {}};
using Bus = brio::SpiHost<1, pins, brio::DmaTxEngine<1, 1>, brio::DmaRxEngine<1, 2>>;

}  // namespace

extern "C" void DMA1_Channel1_IRQHandler() { (void)Bus::dma_isr(); }
extern "C" void DMA1_Channel2_3_IRQHandler() { (void)Bus::dma_isr(); }
#if defined(VECTOR_NEEDS_BOUND)
extern "C" void SPI1_IRQHandler() { (void)Bus::error_isr(); }
#endif

bool vector_needs_bring_up() {
    return SysClock::init() && Bus::init(clock);
}

#if !defined(VECTOR_NEEDS_LIBRARY)
int main() {
    // The answer is not acted on: the guard reads the image, nobody runs it.
    (void)vector_needs_bring_up();
    for (;;) {
    }
}
#endif
