/*
 * crc.hpp (stm32f4)
 *
 * The STM32F4's CRC calculation unit (chapter 4 of RM0390, RM0090, RM0383
 * and RM0386). The block is version 1 of ST's design, the one with a single
 * fixed polynomial, and its driver is brio/st/crc_v1.hpp: read its opening
 * comment for the types, the smallest use and every rule of calling. This
 * file states what the STM32F4 decides around the block and gives the driver
 * the name a program uses:
 *
 *   Crc     the resource, the one unit of the chip
 *
 * The family's facts (docs/stm32f4/crc.md): every part has one unit, on
 * AHB1, so its cycles are HCLK's.
 */

#pragma once

#include <stdint.h>

#include "stm32f4xx.h"

#include "st/crc_v1.hpp"
#include "stm32f4/chip.hpp"
#include "stm32f4/clock.hpp"

namespace brio {

/// The STM32F4's unit (CrcV1Chip).
struct Stm32f4Crc : Stm32f4Chip {
    [[gnu::always_inline]] static CrcV1Regs::Block<Word>& regs() { return block_at<CrcV1Regs::Block<Word>>(CRC_BASE); }

    /// RCC_AHB1ENR.CRCEN and RCC_AHB1RSTR.CRCRST.
    static void bus_clock(bool on) { Rcc::ahb1_clock(RCC_AHB1ENR_CRCEN, on); }
    static bool bus_clock() { return Rcc::ahb1_clock(RCC_AHB1ENR_CRCEN); }
    static void reset() { Rcc::ahb1_reset(RCC_AHB1RSTR_CRCRST); }
};

static_assert(CrcV1Chip<Stm32f4Crc>);

using Crc = CrcV1<Stm32f4Crc>;

} // namespace brio
