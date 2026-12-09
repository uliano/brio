// test/vector_needs/ch32x035.cpp - the vector needs guard's fixture on the
// CH32X035 (test/vector_needs/CMakeLists.txt): a host with DMA engines,
// which enables its two channels' lines and SPI1's own at init() and states
// in the image that the program must bind them (brio/ch32x035/spi.hpp,
// util/vector_need.hpp). The channels' lines are bound in every build;
// SPI1's only where VECTOR_NEEDS_BOUND is defined. Where VECTOR_NEEDS_LIBRARY
// is defined this is a library of the program's own and library_main.cpp
// holds main(). Built and linked, never run: the guard reads the images.

#include <stdint.h>

#include "ch32x035/clock.hpp"
#include "ch32x035/dma.hpp"
#include "ch32x035/pfic.hpp"
#include "ch32x035/spi.hpp"

namespace {

using SysClock = brio::Clock<brio::ClockSource::internal, 48'000'000>;
constexpr SysClock clock;
// SPI1's default column, or column 2 on a part whose PA7 shares its package
// pin and cannot drive MOSI (the CH32X033F8's).
constexpr brio::SpiPins pins = brio::pad_can_drive(brio::spi1_default_pins.mosi)
                                   ? brio::spi1_default_pins
                                   : brio::SpiPins{.sck = brio::Pad{'A', 11}, .mosi = brio::Pad{'A', 10},
                                                   .miso = brio::Pad{'A', 9}, .remap = 2};
using Bus = brio::SpiHost<1, pins, brio::DmaTxEngine<3, uint8_t>, brio::DmaRxEngine<2, uint8_t>>;

}  // namespace

BRIO_CH32_VECTOR(dma1_channel2_handler) { (void)Bus::dma_isr(); }
BRIO_CH32_VECTOR(dma1_channel3_handler) { (void)Bus::dma_isr(); }
#if defined(VECTOR_NEEDS_BOUND)
BRIO_CH32_VECTOR(spi1_handler) { (void)Bus::error_isr(); }
#endif

#if defined(VECTOR_NEEDS_ENGINE_DEFAULT)
// One more engine, armed through its plainest call - which arms its
// completion and its error every time - with its line left unbound.
volatile uint32_t vector_needs_cell;
void vector_needs_engine() {
    brio::DmaTxEngine<4, uint8_t>::arm(&vector_needs_cell);   // channel 4's line, unbound
}
#else
void vector_needs_engine() {}
#endif

bool vector_needs_bring_up() {
    vector_needs_engine();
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
