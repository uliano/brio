/*
 * crs.hpp (stm32g4)
 *
 * The STM32G4's clock recovery system (RM0440 ch. 8), which trims the HSI48
 * against a reference. The block is version 1 of ST's design, and its driver
 * is brio/st/crs_v1.hpp: read its opening comment for the smallest use, every
 * rule of calling and the numbers. This file states what the STM32G4 decides
 * around the block and gives the driver the names a program uses:
 *
 *   Crs             the block
 *   CrsConfig       what Crs::start() takes; the defaults are the USB's frames
 *   crs_usb_felim   the tolerance limit against them, 74 ticks on this family
 *
 * The family's facts (docs/stm32g4/crs.md):
 *
 *  - TRIM has seven bits, 64 out of reset.
 *  - A step of it moves the HSI48 by 0.11 %, 0.18 % at most (DS12288 table 44,
 *    the STM32G474's data sheet; the other parts' were not read).
 *  - The program starts the HSI48 (Rcc::hsi48_enable(), stm32g4/clock.hpp).
 */

#pragma once

#include <stdint.h>

#include "stm32g4xx.h"

#include "st/crs_v1.hpp"
#include "stm32g4/chip.hpp"
#include "stm32g4/clock.hpp"
#include "stm32g4/device_tables.hpp"

namespace brio {

/// A step of TRIM, in ppm of 48 MHz: typical and at most (DS12288 table 44).
inline constexpr uint32_t hsi48_trim_step_ppm = 1100u;
inline constexpr uint32_t hsi48_trim_step_max_ppm = 1800u;

/// The STM32G4's block (CrsV1Chip).
struct Stm32g4Crs : Stm32g4Chip {
    using Regs = CrsV1Regs;
    [[gnu::always_inline]] static Regs::Block<Word>& regs() { return block_at<Regs::Block<Word>>(CRS_BASE); }

    /// RCC_APB1ENR1.CRSEN and RCC_APB1RSTR1.CRSRST (7.4.17, 7.4.11).
    static void bus_clock(bool on) { Rcc::apb1r1_clock(RCC_APB1ENR1_CRSEN, on); }
    static bool bus_clock() { return Rcc::apb1r1_clock(RCC_APB1ENR1_CRSEN); }
    static void reset() { Rcc::apb1r1_reset(RCC_APB1RSTR1_CRSRST); }

    static bool oscillator_ready() { return Rcc::hsi48_ready(); }
    static constexpr uint32_t trim_step_max_ppm = hsi48_trim_step_max_ppm;
};

static_assert(CrsV1Chip<Stm32g4Crs>);

/// The tolerance limit against the USB's frames.
inline constexpr uint8_t crs_usb_felim = crs_usb_felim_for(hsi48_trim_step_max_ppm);
static_assert(crs_usb_felim + crs_usb_frame_ticks < crs_usb_limit_ticks);

using Crs = CrsV1<Stm32g4Crs>;
using CrsConfig = Crs::Config;

} // namespace brio
