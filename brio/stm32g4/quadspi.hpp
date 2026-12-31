/*
 * quadspi.hpp (stm32g4)
 *
 * The STM32G4's Quad-SPI memory interface (RM0440 ch. 20), for a program
 * whose board carries a serial flash on those pads. The block is version 1
 * of ST's design and its driver is brio/st/quadspi_v1.hpp, which the STM32F4
 * shares: read its opening comment for the smallest use, the verbs and every
 * rule of calling (its section numbers are RM0386's chapter 13; here they are
 * 20.x). This file states what the STM32G4 decides around the block and gives
 * the driver the name a program uses:
 *
 *   Quadspi           the block: init(), command(), write(), read(), poll(),
 *                     map() and window(), isr()
 *   qspi_config_ok()  whether a QspiConfig fits this family's block
 *
 * The family's facts (docs/stm32g4/quadspi.md):
 *
 *  - The G47x, G48x and G49x/G4Ax parts carry the block, which the device
 *    header says with QSPI_R_BASE; on the others naming a verb of `Quadspi` does
 *    not compile.
 *  - The FIFO holds 16 bytes, half of the STM32F4's, so a threshold above 16
 *    is refused.
 *  - The window is 256 Mbytes at 0x9000 0000.
 */

#pragma once

#include <stdint.h>

#include "stm32g4xx.h"

#include "st/quadspi_v1.hpp"
#include "stm32g4/chip.hpp"
#include "stm32g4/clock.hpp"
#include "stm32g4/device_tables.hpp"
#include "util/register.hpp"

namespace brio {

/// The STM32G4's block (QuadspiV1Chip): on AHB3, behind QSPIEN and QSPIRST.
struct Stm32g4Quadspi : Stm32g4Chip {
    using Regs = QuadspiV1G4Regs;

    static constexpr bool present = quadspi_present();
    [[gnu::always_inline]] static Regs::Block<Word>& regs() { return block_at<Regs::Block<Word>>(quadspi_base()); }
    static constexpr IRQn_Type irq() { return quadspi_irq(); }

    static void clock(bool on) { Rcc::ahb3_clock(quadspi_clock_mask(), on); }
    static bool clock() { return Rcc::ahb3_clock(quadspi_clock_mask()); }
    static void reset() { Rcc::ahb3_reset(quadspi_reset_mask()); }

    static constexpr QuadspiWindow window_facts = quadspi_window();
    static const volatile uint8_t* window() {
        return window_facts.known ? reinterpret_cast<const volatile uint8_t*>(window_facts.base) : nullptr;
    }
};

static_assert(QuadspiV1Chip<Stm32g4Quadspi>);

// ---- the names a program uses ------------------------------------------------------

using Quadspi = QuadspiV1<Stm32g4Quadspi>;

constexpr bool qspi_config_ok(const QspiConfig& c) { return quadspi_v1_config_ok(c, QuadspiV1G4Regs::fifo_bytes); }

} // namespace brio
