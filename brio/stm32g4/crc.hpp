/*
 * crc.hpp (stm32g4)
 *
 * The STM32G4's CRC calculation unit (RM0440 ch. 16). The block is
 * version 3 of ST's design and its driver is brio/st/crc_v3.hpp: read its
 * opening comment for the types, the smallest use and every rule of calling.
 * This file states what the STM32G4 decides around the block and gives
 * the driver the name a program uses:
 *
 *   Crc                   the resource, the one unit of the chip
 *   crc_config_valid(c)   whether this part's unit takes a CrcConfig
 *
 * The family's facts (docs/stm32g4/crc.md):
 *
 *  - Every part has one unit, the same on all of them: no byte or half-word
 *    swaps, so a CrcConfig that names one is refused.
 *  - It is an AHB1 peripheral, so its cycles are HCLK's.
 */

#pragma once

#include <stdint.h>

#include "stm32g4xx.h"

#include "st/crc_v3.hpp"
#include "stm32g4/chip.hpp"
#include "stm32g4/clock.hpp"
#include "stm32g4/device_tables.hpp"

namespace brio {

/// The STM32G4's unit (CrcV3Chip).
struct Stm32g4Crc : Stm32g4Chip {
    [[gnu::always_inline]] static CrcV3Regs::Block<Word>& regs() {
        return block_at<CrcV3Regs::Block<Word>>(CRC_BASE);
    }

    /// RCC_AHB1ENR.CRCEN and RCC_AHB1RSTR.CRCRST (7.4.14, 7.4.8).
    static void bus_clock(bool on) { Rcc::ahb1_clock(RCC_AHB1ENR_CRCEN, on); }
    static bool bus_clock() { return Rcc::ahb1_clock(RCC_AHB1ENR_CRCEN); }
    static void reset() { Rcc::ahb1_reset(RCC_AHB1RSTR_CRCRST); }

    static constexpr bool has_reverse_type = false;
};

static_assert(CrcV3Chip<Stm32g4Crc>);

// ---- the names a program uses ------------------------------------------------------

using Crc = CrcV3<Stm32g4Crc>;

constexpr bool crc_config_valid(const CrcConfig& c) { return crc_config_valid(c, Stm32g4Crc::has_reverse_type); }

} // namespace brio
