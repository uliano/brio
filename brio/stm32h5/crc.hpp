/*
 * crc.hpp (stm32h5)
 *
 * The STM32H5's CRC calculation unit (RM0481 ch. 19). The block is
 * version 3 of ST's design and its driver is brio/st/crc_v3.hpp: read its
 * opening comment for the types, the smallest use and every rule of calling.
 * This file states what the STM32H5 decides around the block and gives
 * the driver the name a program uses:
 *
 *   Crc                   the resource, the one unit of the chip
 *   crc_config_valid(c)   whether this part's unit takes a CrcConfig
 *
 * The family's facts (docs/stm32h5/crc.md):
 *
 *  - Every part has one unit. The byte and half-word swaps (CrcSwap) are on
 *    the STM32H543 and H553 (RM0481 19.3) and wherever else the device header
 *    declares their bits, the STM32H5E4, H5E5, H5F4 and H5F5
 *    (stm32h5/device_tables.hpp); elsewhere a CrcConfig that names one is
 *    refused.
 *  - It is an AHB1 peripheral, so its cycles are HCLK's.
 */

#pragma once

#include <stdint.h>

#include "stm32h5xx.h"

#include "st/crc_v3.hpp"
#include "stm32h5/chip.hpp"
#include "stm32h5/clock.hpp"
#include "stm32h5/device_tables.hpp"

namespace brio {

/// The STM32H5's unit (CrcV3Chip).
struct Stm32h5Crc : Stm32h5Chip {
    [[gnu::always_inline]] static CrcV3Regs::Block<Word>& regs() {
        return block_at<CrcV3Regs::Block<Word>>(CRC_BASE);
    }

    /// RCC_AHB1ENR.CRCEN and RCC_AHB1RSTR.CRCRST (11.8.26, 11.8.19).
    static void bus_clock(bool on) { Rcc::ahb1_clock(RCC_AHB1ENR_CRCEN, on); }
    static bool bus_clock() { return Rcc::ahb1_clock(RCC_AHB1ENR_CRCEN); }
    static void reset() { Rcc::ahb1_reset(RCC_AHB1RSTR_CRCRST); }

    static constexpr bool has_reverse_type = crc_has_reverse_type;
};

static_assert(CrcV3Chip<Stm32h5Crc>);

// ---- the names a program uses ------------------------------------------------------

using Crc = CrcV3<Stm32h5Crc>;

constexpr bool crc_config_valid(const CrcConfig& c) { return crc_config_valid(c, Stm32h5Crc::has_reverse_type); }

} // namespace brio
