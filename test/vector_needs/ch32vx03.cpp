// test/vector_needs/ch32vx03.cpp - the vector needs guard's fixture on the
// CH32V203 and CH32V303 (test/vector_needs/CMakeLists.txt): a host with DMA engines,
// which enables its two channels' lines and SPI1's own at init() and states
// in the image that the program must bind them (brio/ch32vx03/spi.hpp,
// util/vector_need.hpp). The channels' lines are bound in every build;
// SPI1's only where VECTOR_NEEDS_BOUND is defined. Where VECTOR_NEEDS_LIBRARY
// is defined this is a library of the program's own and library_main.cpp
// holds main(). Built and linked, never run: the guard reads the images.

#include <stdint.h>

#include "ch32vx03/clock.hpp"
#include "ch32vx03/dma.hpp"
#include "ch32vx03/pfic.hpp"
#include "ch32vx03/spi.hpp"

namespace {

using SysClock = brio::Clock<brio::ClockSource::pll, 144'000'000>;
constexpr SysClock clock;
using Bus = brio::SpiHost<1, brio::spi1_default_pins, brio::DmaTxEngine<1, 3, uint8_t>, brio::DmaRxEngine<1, 2, uint8_t>>;

}  // namespace

BRIO_CH32_VECTOR(dma1_channel2_handler) { (void)Bus::dma_rx_isr(); }
BRIO_CH32_VECTOR(dma1_channel3_handler) { (void)Bus::dma_tx_isr(); }
#if defined(VECTOR_NEEDS_BOUND)
BRIO_CH32_VECTOR(spi1_handler) { (void)Bus::error_isr(); }
#endif

#if defined(VECTOR_NEEDS_ENGINE_DEFAULT)
// One more engine, armed through its plainest call - which arms its
// completion and its error every time - with its line left unbound.
volatile uint32_t vector_needs_cell;
void vector_needs_engine() {
    (void)brio::DmaTxEngine<1, 4, uint8_t>::arm(&vector_needs_cell);   // channel 4's line, unbound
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
