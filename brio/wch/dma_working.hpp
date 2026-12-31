/*
 * dma_working.hpp
 *
 * One question about a DMA controller of st/bdma_v1.hpp's kind, asked of its
 * registers: is any of its channels moving data, or waiting for a request to?
 * The kernel's idle path of a WCH part asks it, because in the Sleep of
 * several of them no bus master but the core gets a cycle, and a block started
 * before the sleep stands still until the core wakes (each family's dma.md says
 * on which parts that was measured). It is apart from the driver so that a
 * platform can ask it without the engines.
 *
 *     if (dma_any_working(regs, 7)) { ... }        // seven channels
 *
 * Loads alone, two a channel; any context. The controller's clock gate must
 * be open, which is the caller's to know: behind a closed one nothing runs.
 */

#pragma once

#include <stdint.h>

#include "st/regs/bdma_v1.hpp"

namespace brio {

/// Whether one of the first `channels` channels works: enabled, and circular
/// or with items left. EN alone would not tell: it stays set after a block
/// that is over, its count at zero.
template <typename Word>
bool dma_any_working(const BdmaV1Regs::Block<Word>& regs, uint8_t channels) {
    using Ccr = BdmaV1Regs::Ccr;
    const BdmaV1Regs::Channel<Word>* c = &regs.channel[0];
    const BdmaV1Regs::Channel<Word>* const end = c + channels;
    do {
        const uint32_t ccr = c->CCR;
        if ((ccr & Ccr::en) != 0u && ((ccr & Ccr::circ) != 0u || c->CNDTR != 0u)) {
            return true;
        }
    } while (++c != end);
    return false;
}

} // namespace brio
