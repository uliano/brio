/*
 * fdcan.hpp (stm32g4)
 *
 * The STM32G4's FD controller area network (RM0440 ch. 44). The block is
 * version 1 of ST's FDCAN and its driver is brio/st/fdcan_v1.hpp, which the
 * STM32G0 and the STM32H5 share: read its opening comment for the types, the
 * smallest use and every rule of calling. This file states what the STM32G4
 * decides around the block and gives the driver's types the names a program
 * uses:
 *
 *   Fdcan<1>, Fdcan<2>, Fdcan<3>   the modules
 *   FdcanPad<sel>                  a pad handed to FDCANn_RX or FDCANn_TX
 *
 * The family's facts (docs/stm32g4/fdcan.md):
 *
 *  - One, two or three modules by the part: the G473, G474, G483 and G484
 *    have three, the G471, G491 and G4A1 two, the others one.
 *  - The kernel clock's selector comes out of a reset on the HSE (7.4.26),
 *    which most programs do not run: a program names its source with
 *    kernel_clock() before enter(), and a source that is not running is
 *    refused.
 *  - Two interrupt lines a module, shared with nothing.
 */

#pragma once

#include <stdint.h>

#include "stm32g4xx.h"

#include "st/fdcan_v1.hpp"
#include "stm32g4/chip.hpp"
#include "stm32g4/clock.hpp"
#include "stm32g4/device_tables.hpp"
#include "stm32g4/pin.hpp"

namespace brio {

/// RCC_CCIPR.FDCANSEL (7.4.26). `pclk` always runs. `hse` runs under a clock
/// task rooted in the HSE, or where the program started it (Rcc). The clock
/// task leaves the PLL's Q output off, so `pllq` needs a program that turns
/// it on.
enum class FdcanClock : uint8_t { hse = 0, pllq = 1, pclk = 2 };

/// The STM32G4's instances of the block (FdcanV1Chip).
struct Stm32g4Fdcan : Stm32g4Chip {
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
    template <uint8_t n>
    static constexpr IRQn_Type irq(uint8_t line) {
        return fdcan_irq(n, line);
    }

    /// RCC_APB1ENR1.FDCANEN and RCC_APB1RSTR1.FDCANRST (7.4.17, 7.4.11).
    static void fdcan_clock(bool on) { Rcc::apb1r1_clock(fdcan_gate_mask, on); }
    static bool fdcan_clock() { return Rcc::apb1r1_clock(fdcan_gate_mask); }
    static void fdcan_reset() { Rcc::apb1r1_reset(fdcan_gate_mask); }

    /// Whether the source runs now, by the RCC's own flags.
    static bool runs(FdcanClock c) {
        switch (c) {
            case FdcanClock::hse: return Rcc::hse_ready();
            case FdcanClock::pllq: return Rcc::pll_ready() && (RCC->PLLCFGR & RCC_PLLCFGR_PLLQEN) != 0u;
            case FdcanClock::pclk: return true;
        }
        return false;
    }
    static bool kernel_clock(FdcanClock c) {
        if (!runs(c)) {
            return false;
        }
        Rcc::kernel_clock(fdcan_clock_select_pos, static_cast<uint32_t>(c));
        return true;
    }
    static uint8_t kernel_clock() { return static_cast<uint8_t>(Rcc::kernel_clock(fdcan_clock_select_pos)); }
};

static_assert(FdcanV1Chip<Stm32g4Fdcan>);
static_assert(!fdcan_present(2) || fdcan_ram_base(2) - fdcan_ram_base(1) == FdcanV1Ram::bytes);

// ---- the names a program uses ------------------------------------------------------

template <uint8_t n>
using Fdcan = FdcanV1<Stm32g4Fdcan, n>;

template <PinSel sel>
using FdcanPad = FdcanV1Pad<Stm32g4Fdcan, sel>;

} // namespace brio
