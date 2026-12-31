/*
 * fdcan.hpp (stm32g0)
 *
 * The STM32G0's FD controller area network (RM0444 ch. 36). The block is
 * version 1 of ST's FDCAN and its driver is brio/st/fdcan_v1.hpp, which the
 * STM32G4 and the STM32H5 share: read its opening comment for the types, the
 * smallest use and every rule of calling. This file states what the STM32G0
 * decides around the block and gives the driver's types the names a program
 * uses:
 *
 *   Fdcan<1>, Fdcan<2>   the two modules
 *   FdcanPad<sel>        a pad handed to FDCANn_RX or FDCANn_TX
 *
 * The family's facts (docs/stm32g0/fdcan.md):
 *
 *  - The STM32G0B1 and G0C1 have both modules and no other part has any
 *    (RM0444 table 1): there Fdcan<n> refuses to compile, while the
 *    protocol's arithmetic - bit timing, DLC codes, the elements' codecs -
 *    compiles on every part.
 *  - The kernel clock's selector sits in CCIPR2 and its reset value is the
 *    APB clock (5.4.22). The other two sources are refused: the clock task
 *    turns neither the PLL's Q output nor the crystal on.
 *  - The interrupt outputs share the vectors of TIM16 and TIM17, output 0 of
 *    BOTH modules on the first and output 1 of both on the second (table
 *    61), so a handler calls each module's body and the timer's.
 */

#pragma once

#include <stdint.h>

#include "stm32g0xx.h"

#include "st/fdcan_v1.hpp"
#include "stm32g0/chip.hpp"
#include "stm32g0/clock.hpp"
#include "stm32g0/device_tables.hpp"
#include "stm32g0/pin.hpp"

namespace brio {

/// RCC_CCIPR2.FDCANSEL (5.4.22). Only `pclk` is reachable: the clock task
/// builds SYSCLK from HSI16 or the PLL's R output and starts neither of the
/// other two, so Fdcan<n>::kernel_clock() refuses them.
enum class FdcanClock : uint8_t {
    pclk = 0,   ///< the APB clock, `Clock<>::pclk_hz`
    pllq = 1,   ///< PLLQCLK
    hse = 2,    ///< HSE
};

/// The STM32G0's instances of the block (FdcanV1Chip).
struct Stm32g0Fdcan : Stm32g0Chip {
    using FdcanClock = brio::FdcanClock;
    using PinPull = brio::PinPull;

    template <uint8_t n>
    static constexpr bool present() {
        return fdcan_present(n);
    }
    template <uint8_t n>
    [[gnu::always_inline]] static FdcanV1Regs::Block<Word>& regs() {
        return block_at<FdcanV1Regs::Block<Word>>(fdcan_base(n));
    }
    template <uint8_t n>
    [[gnu::always_inline]] static Word* ram() {
        return reinterpret_cast<Word*>(fdcan_ram_base(n));
    }
    /// One line an output, whichever the module.
    template <uint8_t n>
    static constexpr IRQn_Type irq(uint8_t line) {
        return fdcan_irq(line);
    }

    /// RCC_APBENR1.FDCANEN and RCC_APBRSTR1.FDCANRST (5.4.15, 5.4.11).
    static void fdcan_clock(bool on) { Rcc::apb1_clock(fdcan_clock_mask(), on); }
    static bool fdcan_clock() { return Rcc::apb1_clock(fdcan_clock_mask()); }
    static void fdcan_reset() { Rcc::apb1_reset(fdcan_reset_mask()); }

    static bool kernel_clock(FdcanClock c) {
        return c == FdcanClock::pclk && Rcc::kernel_clock2(fdcan_clock_select_pos(), static_cast<uint8_t>(c));
    }
    static uint8_t kernel_clock() { return Rcc::kernel_clock2(fdcan_clock_select_pos()); }
};

static_assert(FdcanV1Chip<Stm32g0Fdcan>);
static_assert(fdcan_ram_size_bytes == FdcanV1Ram::bytes);

// ---- the names a program uses ------------------------------------------------------

template <uint8_t n>
using Fdcan = FdcanV1<Stm32g0Fdcan, n>;

template <PinSel sel>
using FdcanPad = FdcanV1Pad<Stm32g0Fdcan, sel>;

} // namespace brio
