/*
 * reset.hpp (stm32g4)
 *
 * The STM32G4's two watchdogs, under the names a program uses:
 *
 *   Iwdg   the independent watchdog (RM0440 ch. 35): on an oscillator of its
 *          own, stopped by nothing but a reset. Version 2 of ST's block, the
 *          driver in brio/st/iwdg_v1.hpp.
 *   Wwdg   the system window watchdog (ch. 36), on the bus clock. Version 2,
 *          the driver in brio/st/wwdg_v1.hpp.
 *
 *     if (!brio::Iwdg::arm(brio::IwdgConfig{.prescaler = brio::IwdgPrescaler::div8,
 *                                           .reload = 0x0EEE})) { ... }   // an update did not cross
 *     for (;;) { brio::Iwdg::refresh(); ... }                             // about a second of rope
 *
 * Read the two drivers' opening comments for the verbs and their rules of
 * calling. This file states what the STM32G4 decides around the blocks; what
 * that is, and what this stratum does not have, is docs/stm32g4/reset.md:
 * there is no driver of the reset flags, of the fault switches or of a
 * reporter across a reset here.
 */

#pragma once

#include <stdint.h>

#include "stm32g4xx.h"

#include "st/iwdg_v1.hpp"
#include "st/wwdg_v1.hpp"
#include "stm32g4/chip.hpp"
#include "stm32g4/clock.hpp"

namespace brio {

/// The STM32G4's independent watchdog: version 2 of the block, with a window.
/// It has no bus clock enable and answers its registers out of reset.
struct Stm32g4Iwdg : Stm32g4Chip {
    using Regs = IwdgV2Regs;
    [[gnu::always_inline]] static Regs::Block<Word>& regs() { return block_at<Regs::Block<Word>>(IWDG_BASE); }

    /// Six steps of the slowest prescaler at the LSI's floor, 6 x 256 /
    /// 29.5 kHz (DS12288 table 45), are 52 ms, 8.9 million cycles at 170 MHz;
    /// a turn of sync()'s loop is at least Stm32g4Chip::poll_turn_cycles, so
    /// 4'000'000 turns are three times the crossing.
    static constexpr uint32_t sync_turns = 4'000'000;

    /// DBGMCU_APB1FZR1.DBG_IWDG_STOP (47.16.4), which the core and a
    /// debugger both write. A read-modify-write: setup's.
    static bool debug_freeze() { return (DBGMCU->APB1FZR1 & DBGMCU_APB1FZR1_DBG_IWDG_STOP) != 0u; }
    static void debug_freeze(bool on) {
        DBGMCU->APB1FZR1 = on ? (DBGMCU->APB1FZR1 | DBGMCU_APB1FZR1_DBG_IWDG_STOP)
                              : (DBGMCU->APB1FZR1 & ~DBGMCU_APB1FZR1_DBG_IWDG_STOP);
    }
};

/// The STM32G4's window watchdog: version 2 of the block.
struct Stm32g4Wwdg : Stm32g4Chip {
    using Regs = WwdgV2Regs;
    [[gnu::always_inline]] static Regs::Block<Word>& regs() { return block_at<Regs::Block<Word>>(WWDG_BASE); }

    /// Position 0 of the vector table, the WWDG's alone.
    static constexpr IRQn_Type irq() { return WWDG_IRQn; }

    /// RCC_APB1ENR1.WWDGEN, clear at reset, set by software and "reset by
    /// hardware system reset" (7.4.17): bus_clock(false) does not close it.
    static constexpr bool gate_closes = false;
    static void bus_clock(bool on) { Rcc::apb1r1_clock(RCC_APB1ENR1_WWDGEN, on); }
    static bool bus_clock() { return Rcc::apb1r1_clock(RCC_APB1ENR1_WWDGEN); }

    /// DBGMCU_APB1FZR1.DBG_WWDG_STOP, the other watchdog's neighbour.
    static bool debug_freeze() { return (DBGMCU->APB1FZR1 & DBGMCU_APB1FZR1_DBG_WWDG_STOP) != 0u; }
    static void debug_freeze(bool on) {
        DBGMCU->APB1FZR1 = on ? (DBGMCU->APB1FZR1 | DBGMCU_APB1FZR1_DBG_WWDG_STOP)
                              : (DBGMCU->APB1FZR1 & ~DBGMCU_APB1FZR1_DBG_WWDG_STOP);
    }
};

static_assert(IwdgV1Chip<Stm32g4Iwdg> && WwdgV1Chip<Stm32g4Wwdg>);

/// The names a program uses. iwdg_config_valid(), iwdg_divider(),
/// iwdg_nominal_ms(), wwdg_config_valid(), wwdg_step_cycles() and
/// wwdg_timeout_us() come with them (docs/st/iwdg_v1.md, wwdg_v1.md).
using Iwdg = IwdgV1<Stm32g4Iwdg>;
using IwdgConfig = Iwdg::Config;
using IwdgPrescaler = Iwdg::Prescaler;

/// It counts PCLK1, which the clock task keeps equal to HCLK and a
/// DynamicClock moves: its time-out and its window scale with the rate.
using Wwdg = WwdgV1<Stm32g4Wwdg>;
using WwdgConfig = Wwdg::Config;
using WwdgPrescaler = Wwdg::Prescaler;

} // namespace brio
