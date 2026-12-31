/*
 * crs.hpp (stm32g0)
 *
 * The clock recovery system of the STM32G0B1 and G0C1 (RM0444 ch. 6), which
 * trims the HSI48 against a reference. The block is version 1 of ST's design,
 * and its driver is brio/st/crs_v1.hpp: read its opening comment for the
 * smallest use, every rule of calling and the numbers. This file states what
 * the STM32G0 decides around the block and gives the driver the names a
 * program uses:
 *
 *   Crs             the block
 *   CrsConfig       what Crs::start() takes; the defaults are the USB's frames
 *   crs_usb_felim   the tolerance limit against them, 74 ticks on this family
 *
 * The family's facts (docs/stm32g0/crs.md):
 *
 *  - The other parts have neither the block nor the HSI48, and declare no
 *    CRS_BASE; there these names do not exist, so a program that uses them does
 *    not compile.
 *  - TRIM has seven bits, 64 out of reset.
 *  - A step of it moves the HSI48 by 0.11 %, 0.18 % at most (DS13560 table 45).
 *  - The program starts the HSI48 (Rcc::hsi48_enable(), stm32g0/clock.hpp).
 */

#pragma once

#include <stdint.h>

#include "stm32g0xx.h"

#include "st/crs_v1.hpp"
#include "stm32g0/chip.hpp"
#include "stm32g0/clock.hpp"
#include "stm32g0/device_tables.hpp"

namespace brio {

#if defined(CRS_BASE)

/// A step of TRIM, in ppm of 48 MHz: typical and at most (DS13560 table 45).
inline constexpr uint32_t hsi48_trim_step_ppm = 1100u;
inline constexpr uint32_t hsi48_trim_step_max_ppm = 1800u;

/// The STM32G0's block (CrsV1Chip).
struct Stm32g0Crs : Stm32g0Chip {
    using Regs = CrsV1Regs;
    [[gnu::always_inline]] static Regs::Block<Word>& regs() { return block_at<Regs::Block<Word>>(CRS_BASE); }

    /// RCC_APBENR1.CRSEN and RCC_APBRSTR1.CRSRST (5.4.15, 5.4.11).
    static void bus_clock(bool on) { Rcc::apb1_clock(RCC_APBENR1_CRSEN, on); }
    static bool bus_clock() { return Rcc::apb1_clock(RCC_APBENR1_CRSEN); }
    static void reset() { Rcc::apb1_reset(RCC_APBRSTR1_CRSRST); }

    static bool oscillator_ready() { return Rcc::hsi48_ready(); }
    static constexpr uint32_t trim_step_max_ppm = hsi48_trim_step_max_ppm;
};

static_assert(CrsV1Chip<Stm32g0Crs>);

/// The tolerance limit against the USB's frames.
inline constexpr uint8_t crs_usb_felim = crs_usb_felim_for(hsi48_trim_step_max_ppm);
static_assert(crs_usb_felim + crs_usb_frame_ticks < crs_usb_limit_ticks);

using Crs = CrsV1<Stm32g0Crs>;
using CrsConfig = Crs::Config;

#endif // CRS_BASE

} // namespace brio
