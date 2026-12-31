// test/vector_needs/stm32f4.cpp - the vector needs guard's fixture on the
// STM32F4 (test/vector_needs/CMakeLists.txt): a host with DMA engines, which
// enables SPI2's own line at init() and states in the image that the program
// must bind it (brio/stm32f4/spi.hpp, util/vector_need.hpp). The two streams'
// lines are bound in every build; SPI2's line only where VECTOR_NEEDS_BOUND
// is defined. Where VECTOR_NEEDS_LIBRARY is defined this is a library of the
// program's own and library_main.cpp holds main(). The engine_default form is
// not built here: this stratum's DMA engines state nothing yet
// (cli/check.py, NEEDS_NO_ENGINE). Built and linked, never run: the guard
// reads the images. SPI2 on PB13, PB14 and PB15 and its cells on DMA1
// streams 4 and 3 are the same on every part with a preset.

#include <stdint.h>

#include "stm32f4/clock.hpp"
#include "stm32f4/dma.hpp"
#include "stm32f4/spi.hpp"

namespace {

using SysClock = brio::Clock<brio::ClockSource::hsi, 16'000'000>;
constexpr SysClock clock;
constexpr brio::SpiPins pins{.sck = {'B', 13, brio::PinFunction::af5},
                             .miso = {'B', 14, brio::PinFunction::af5},
                             .mosi = {'B', 15, brio::PinFunction::af5}};
using Bus = brio::SpiHost<2, pins, brio::DmaTxEngine<1, 4, 0>, brio::DmaRxEngine<1, 3, 0>>;

}  // namespace

extern "C" void DMA1_Stream3_IRQHandler() { (void)Bus::dma_isr(); }
extern "C" void DMA1_Stream4_IRQHandler() { (void)Bus::dma_isr(); }
#if defined(VECTOR_NEEDS_BOUND)
extern "C" void SPI2_IRQHandler() { (void)Bus::error_isr(); }
#endif

bool vector_needs_bring_up() {
    brio::Dma<1>::init();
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
