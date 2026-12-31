// Quad-SPI memory interface family smoke TU: the STM32F4's table for version
// 1 of ST's block, checked, and the driver's every verb
// (test/st/quadspi_v1_verbs.hpp) instantiated over it where the header has
// the block. THE POINT OF THIS TU IS THE ABSENCE AND THE WINDOW: eight of
// the twenty-three headers declare QSPI_R_BASE; the rest have no block, and
// the vocabulary still compiles. Of the eight, the F446 and the F469/F479,
// whose manuals were read, know their memory-mapped window and their DMA
// cell, and the F412 and F413/F423 refuse both.
#include "stm32f4/quadspi.hpp"

#include "../st/quadspi_v1_verbs.hpp"

using namespace brio;

static_assert(QuadspiV1Chip<Stm32f4Quadspi>);
static_assert(quadspi_present() == (quadspi_base() != 0u));
static_assert(quadspi_present() == Stm32f4Quadspi::present);
static_assert(quadspi_present() == (quadspi_clock_mask() != 0u));
static_assert(quadspi_present() == (quadspi_reset_mask() != 0u));
static_assert(!quadspi_window().known || quadspi_present(), "a window without a block is impossible");
static_assert(!quadspi_dma_placements().known || quadspi_present());
static_assert(quadspi_dma_placement_valid(2, 7, 3) == quadspi_dma_placements().known,
              "the one cell, DMA2 stream 7 channel 3 (RM0386 table 30, RM0390 table 29)");
static_assert(!quadspi_dma_placement_valid(1, 7, 3) && !quadspi_dma_placement_valid(2, 6, 3));

// The FIFO's 32 bytes, in the question a program asks.
static_assert(qspi_config_ok(QspiConfig{.fifo_threshold = 32}) && !qspi_config_ok(QspiConfig{.fifo_threshold = 33}));

#if defined(STM32F446xx) || defined(STM32F469xx) || defined(STM32F479xx)
static_assert(quadspi_present() && quadspi_window().known && quadspi_window().base == 0x9000'0000u &&
              quadspi_window().bytes == 256u * 1024u * 1024u);
static_assert(quadspi_dma_placements().known && quadspi_dma_placements().count == 1u);
#elif defined(STM32F412Cx) || defined(STM32F412Rx) || defined(STM32F412Vx) || defined(STM32F412Zx) || \
    defined(STM32F413xx) || defined(STM32F423xx)
static_assert(!quadspi_window().known && !quadspi_dma_placements().known);
#else
static_assert(!quadspi_present() && !quadspi_window().known && !quadspi_dma_placements().known);
#endif

#if defined(QSPI_R_BASE)
static_assert(quadspi_present());
static_assert(Quadspi::irq == QUADSPI_IRQn && Quadspi::window_facts.known == quadspi_window().known);
static_assert(Quadspi::fifo_bytes == (QUADSPI_CR_FTHRES_Msk >> QUADSPI_CR_FTHRES_Pos) + 1u);

template void quadspi_v1_verbs::every_verb<Quadspi>(uint8_t*, uint32_t&);
#endif
