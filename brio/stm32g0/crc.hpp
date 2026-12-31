/*
 * crc.hpp (stm32g0)
 *
 * The STM32G0's CRC calculation unit (RM0444 ch. 14). The block is
 * version 3 of ST's design and its driver is brio/st/crc_v3.hpp: read its
 * opening comment for the types, the smallest use and every rule of calling.
 * This file states what the STM32G0 decides around the block and gives
 * the driver the name a program uses:
 *
 *   Crc                   the resource, the one unit of the chip
 *   crc_config_valid(c)   whether this part's unit takes a CrcConfig
 *
 * The family's facts (docs/stm32g0/crc.md):
 *
 *  - Every part has one unit, the same on all of them: no byte or half-word
 *    swaps, so a CrcConfig that names one is refused.
 *  - It is an AHB peripheral, so its cycles are HCLK's.
 */

#pragma once

#include <stdint.h>

#include "stm32g0xx.h"

#include "st/crc_v3.hpp"
#include "stm32g0/chip.hpp"
#include "stm32g0/clock.hpp"
#include "stm32g0/device_tables.hpp"

namespace brio {

/// The STM32G0's unit (CrcV3Chip).
struct Stm32g0Crc : Stm32g0Chip {
    [[gnu::always_inline]] static CrcV3Regs::Block<Word>& regs() {
        return block_at<CrcV3Regs::Block<Word>>(crc_base());
    }

    /// RCC_AHBENR.CRCEN and RCC_AHBRSTR.CRCRST (5.4.14, 5.4.10).
    static void bus_clock(bool on) { Rcc::ahb_clock(crc_clock_mask(), on); }
    static bool bus_clock() { return Rcc::ahb_clock(crc_clock_mask()); }
    static void reset() { Rcc::ahb_reset(crc_reset_mask()); }

    static constexpr bool has_reverse_type = false;
};

static_assert(CrcV3Chip<Stm32g0Crc>);

// ---- the names a program uses ------------------------------------------------------

using Crc = CrcV3<Stm32g0Crc>;

constexpr bool crc_config_valid(const CrcConfig& c) { return crc_config_valid(c, Stm32g0Crc::has_reverse_type); }

} // namespace brio
