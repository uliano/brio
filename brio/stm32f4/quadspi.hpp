/*
 * quadspi.hpp (stm32f4)
 *
 * The STM32F4's Quad-SPI memory interface (RM0386 ch. 13, RM0390 ch. 12), for
 * a program whose board carries a serial flash on those pads. The block is
 * version 1 of ST's design and its driver is brio/st/quadspi_v1.hpp, which
 * the STM32G4 shares: read its opening comment for the smallest use, the
 * verbs and every rule of calling. This file states what the STM32F4 decides
 * around the block and gives the driver the name a program uses:
 *
 *   Quadspi           the block: init(), command(), write(), read(), poll(),
 *                     map() and window(), isr()
 *   qspi_config_ok()  whether a QspiConfig fits this family's block
 *
 * The family's facts (docs/stm32f4/quadspi.md):
 *
 *  - The F412, F413/F423, F446 and F469/F479 carry the block, which the device
 *    header says with QSPI_R_BASE; on the others naming a verb of `Quadspi` does
 *    not compile.
 *  - The FIFO holds 32 bytes.
 *  - The window is 256 Mbytes at 0x9000 0000 on the F446 and the F469/F479,
 *    whose manuals say so. On the F412 and the F413/F423 it is not known, and
 *    map() refuses; the indirect and status-polling verbs need none.
 */

#pragma once

#include <stdint.h>

#include "stm32f4xx.h"

#include "st/quadspi_v1.hpp"
#include "stm32f4/chip.hpp"
#include "stm32f4/clock.hpp"
#include "stm32f4/device_tables.hpp"
#include "util/register.hpp"

namespace brio {

/// The STM32F4's block (QuadspiV1Chip): on AHB3, behind QSPIEN and QSPIRST.
struct Stm32f4Quadspi : Stm32f4Chip {
    using Regs = QuadspiV1Regs;

    static constexpr bool present = quadspi_present();
    [[gnu::always_inline]] static Regs::Block<Word>& regs() { return block_at<Regs::Block<Word>>(quadspi_base()); }
    static constexpr IRQn_Type irq() { return quadspi_irq(); }

    /// Templates for the F410's sake, which has no AHB3 at all: `R` is Rcc, and
    /// the verb is asked of it only where a program calls.
    template <typename R = Rcc>
    static void clock(bool on) {
        R::ahb3_clock(quadspi_clock_mask(), on);
    }
    template <typename R = Rcc>
    static bool clock() {
        return R::ahb3_clock(quadspi_clock_mask());
    }
    template <typename R = Rcc>
    static void reset() {
        R::ahb3_reset(quadspi_reset_mask());
    }

    static constexpr QuadspiWindow window_facts = quadspi_window();
    static const volatile uint8_t* window() {
        return window_facts.known ? reinterpret_cast<const volatile uint8_t*>(window_facts.base) : nullptr;
    }
};

static_assert(QuadspiV1Chip<Stm32f4Quadspi>);

// ---- the names a program uses ------------------------------------------------------

using Quadspi = QuadspiV1<Stm32f4Quadspi>;

constexpr bool qspi_config_ok(const QspiConfig& c) { return quadspi_v1_config_ok(c, QuadspiV1Regs::fifo_bytes); }

} // namespace brio
