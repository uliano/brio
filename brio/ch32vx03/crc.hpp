/*
 * crc.hpp (ch32vx03)
 *
 * The cyclic redundancy check unit of the CH32V203 and the CH32V303
 * (CH32FV2x_V3xRM ch. 5). The block is version 1 of ST's design, the one
 * with a single fixed polynomial, and its driver is brio/st/crc_v1.hpp: read
 * its opening comment for the types, the smallest use and every rule of
 * calling. This file states what the family decides around the block and
 * gives the driver the name a program uses:
 *
 *   Crc     the resource, the one unit of the chip
 *
 * The family's facts (docs/ch32vx03/crc.md):
 *
 *  - Every part has one unit, on the HB bus, so its cycles are HCLK's.
 *  - It has no reset line: bits [11:0] of RCC_AHBRSTR are reserved (3.4.11).
 *    There is no reset_block() here, and what idr() holds stays until a
 *    system reset.
 *  - With the gate shut the block keeps its state, a store is dropped in
 *    silence, and a read comes back as the last word the bus carried
 *    (measured on the CH32V203C8T6).
 */

#pragma once

#include <stdint.h>

#include "ch32vx03/chip.hpp"
#include "ch32vx03/clock.hpp"
#include "ch32vx03/device.hpp"
#include "st/crc_v1.hpp"
#include "util/register.hpp"

namespace brio {

/// The family's unit (CrcV1Chip).
struct Ch32vx03Crc : Ch32vx03Chip {
    [[gnu::always_inline]] static CrcV1Regs::Block<Word>& regs() {
        return block_at<CrcV1Regs::Block<Word>>(hb_base + 0x3000);
    }

    /// RCC_HBPCENR.CRCEN, clear at reset (3.4.6).
    static void bus_clock(bool on) {
        if (on) {
            Rcc::enable(Bus::hb, rcc_hb_crc);
        } else {
            Rcc::disable(Bus::hb, rcc_hb_crc);
        }
    }
    static bool bus_clock() { return Rcc::enabled(Bus::hb, rcc_hb_crc); }
};

static_assert(CrcV1Chip<Ch32vx03Crc>);

using Crc = CrcV1<Ch32vx03Crc>;

} // namespace brio
