/*
 * dma_working.hpp
 *
 * What the kernel's idle path needs of the CH32X035's DMA controller and nothing
 * else: where its registers are, its clock gate, how many channels it has, and
 * whether one of them works. In this
 * part's Sleep the controller moves nothing
 * (ch32x035/platform.hpp asks before it sleeps). The driver is ch32x035/dma.hpp.
 */

#pragma once

#include <stdint.h>

#include "ch32x035/device.hpp"
#include "ch32x035/dma_engine.hpp"
#include "util/register.hpp"
#include "wch/dma_working.hpp"

namespace brio {

/// The controller's registers (st/regs/bdma_v1.hpp).
[[gnu::always_inline]] inline BdmaV1Regs::Block<MmioWord>& dma_block() {
    return block_at<BdmaV1Regs::Block<MmioWord>>(hb_base);
}
/// Its clock gate.
[[gnu::always_inline]] inline bool dma_clock_open() { return (rcc()->AHBPCENR & rcc_hb_dma1) != 0u; }

/// Whether any channel is moving data or waiting to. One load with the gate
/// closed, two a channel with it open.
inline bool dma_channels_working() {
    return dma_clock_open() && dma_any_working(dma_block(), dma_channel_count);
}

} // namespace brio
