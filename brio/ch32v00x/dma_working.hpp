/*
 * dma_working.hpp
 *
 * What the kernel's idle path needs of the CH32V00x's DMA controller and nothing
 * else: where its registers are, its clock gate, how many channels it has, and
 * whether one of them works. In the
 * Sleep of the CH32V003 the controller moves nothing
 * (ch32v00x/platform.hpp asks before it sleeps). The driver is ch32v00x/dma.hpp.
 */

#pragma once

#include <stdint.h>

#include "ch32v00x/device.hpp"
#include "util/register.hpp"
#include "wch/dma_working.hpp"

namespace brio {

inline constexpr uint8_t dma_channel_count = 7;
/// RCC_HBPCENR's bit for the controller; closed at reset.
inline constexpr uint32_t rcc_hb_dma1 = 1UL << 0;

/// The controller's registers (st/regs/bdma_v1.hpp).
[[gnu::always_inline]] inline BdmaV1Regs::Block<MmioWord>& dma_block() {
    return block_at<BdmaV1Regs::Block<MmioWord>>(hb_base);
}
/// Its clock gate.
[[gnu::always_inline]] inline bool dma_clock_open() { return (rcc()->HBPCENR & rcc_hb_dma1) != 0u; }

/// Whether any channel is moving data or waiting to. One load with the gate
/// closed, two a channel with it open.
inline bool dma_channels_working() {
    return dma_clock_open() && dma_any_working(dma_block(), dma_channel_count);
}

} // namespace brio
