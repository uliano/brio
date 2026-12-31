// Quad-SPI memory interface family smoke TU: the STM32G4's table for version
// 1 of ST's block, checked, and the driver's every verb
// (test/st/quadspi_v1_verbs.hpp) instantiated over it where the header has
// the block: seven of the thirteen headers, the categories 3 and 4.
#include "stm32g4/quadspi.hpp"

#include "../st/quadspi_v1_verbs.hpp"

using namespace brio;

static_assert(QuadspiV1Chip<Stm32g4Quadspi>);
static_assert(quadspi_present() == Stm32g4Quadspi::present);
static_assert(quadspi_present() == (quadspi_clock_mask() != 0u));
static_assert(quadspi_present() == (quadspi_reset_mask() != 0u));
static_assert(quadspi_present() == quadspi_window().known);

// The FIFO's 16 bytes, in the question a program asks.
static_assert(qspi_config_ok(QspiConfig{.fifo_threshold = 16}) && !qspi_config_ok(QspiConfig{.fifo_threshold = 17}));

#if defined(QSPI_R_BASE)
static_assert(quadspi_window().base == 0x9000'0000u && quadspi_window().bytes == 256u * 1024u * 1024u);
static_assert(Quadspi::irq == 95 && Quadspi::fifo_bytes == (QUADSPI_CR_FTHRES_Msk >> QUADSPI_CR_FTHRES_Pos) + 1u);

template void quadspi_v1_verbs::every_verb<Quadspi>(uint8_t*, uint32_t&);
#endif
