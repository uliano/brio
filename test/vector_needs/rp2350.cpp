// test/vector_needs/rp2350.cpp - the vector needs guard's fixture on the
// RP2350 (test/vector_needs/CMakeLists.txt): a host with DMA engines,
// which enables SPI0's own line at init() and states in the image that the
// program must bind it (brio/pl022/spi.hpp, util/vector_need.hpp). The DMA
// line is bound in every build; SPI0's line only where VECTOR_NEEDS_BOUND is
// defined. Where VECTOR_NEEDS_LIBRARY is defined this is a library of the
// program's own and library_main.cpp holds main(). Built and linked, never
// run: the guard reads the images.

#include <stdint.h>

#include "rp2350/clock.hpp"
#include "rp2350/dma.hpp"
#include "rp2350/spi.hpp"

namespace {

using SysClock = brio::Clock<brio::ClockSource::pll, 150'000'000UL>;
constexpr SysClock clock;
constexpr brio::SpiPins pins{.sck = 18, .tx = 19, .rx = 16};
using Bus = brio::SpiHost<0, pins, brio::DmaTxEngine<4, uint16_t>, brio::DmaRxEngine<5, uint16_t>>;

}  // namespace

extern "C" void isr_dma_0() { (void)Bus::dma_isr(); }
#if defined(VECTOR_NEEDS_BOUND)
extern "C" void isr_spi0() { (void)Bus::error_isr(); }
#endif

#if defined(VECTOR_NEEDS_ENGINE_DEFAULT)
// One more engine, armed through its plainest call - which arms its
// completion and its error every time - with its line left unbound.
volatile uint32_t vector_needs_cell;
void vector_needs_engine() {
    brio::DmaTxEngine<6, uint8_t, 1>::arm(&vector_needs_cell, brio::Dreq::pio1_tx0);   // DMA_IRQ_1, unbound
}
#else
void vector_needs_engine() {}
#endif

bool vector_needs_bring_up() {
    vector_needs_engine();
    return SysClock::init() && brio::Dma::init() && Bus::init(clock);
}

#if !defined(VECTOR_NEEDS_LIBRARY)
int main() {
    // The answer is not acted on: the guard reads the image, nobody runs it.
    (void)vector_needs_bring_up();
    for (;;) {
    }
}
#endif
