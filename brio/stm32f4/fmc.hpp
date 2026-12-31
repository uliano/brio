/*
 * fmc.hpp (stm32f4)
 *
 * The STM32F4's flexible memory controller (RM0090 ch. 37, RM0386 ch. 12,
 * RM0390 ch. 11), for a program whose board carries a memory on its address and
 * data pads: an SDRAM, a static RAM or a NOR flash, reached by a plain load or
 * store. The block is versions 1 and 2 of ST's design and its driver is
 * brio/st/fmc_v1.hpp: read its opening comment for the smallest use, the
 * verbs and every rule of calling. This file states what the STM32F4 decides
 * around the block and gives the driver the names a program uses:
 *
 *   Fmc                the block: clock(), reset(), the interrupt line, the
 *                      windows, which banks the part has
 *   FmcSdram<1|2>      an SDRAM bank: initialize(), at<T>(), the refresh
 *                      timer, self-refresh and power-down
 *   FmcNorPsram<1..4>  a static bank, every field of its three registers
 *   FmcSram<n>,        the two tasks over it
 *   FmcNor<n>
 *
 * The family's facts (docs/stm32f4/fmc.md):
 *
 *  - The F427/F437 and the F429/F439 carry version 1, the F446 and the
 *    F469/F479 version 2. On the others naming one of these types does not
 *    compile; the F405 class, the F412 and the F413/F423 have another block in
 *    its place, the FSMC, which has no SDRAM controller and no driver here.
 *  - The windows are the same on every part that has the block (RM0090 37.4,
 *    figure 457).
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include <type_traits>

#include "stm32f4xx.h"

#include "st/fmc_v1.hpp"
#include "stm32f4/chip.hpp"
#include "stm32f4/clock.hpp"
#include "stm32f4/device_tables.hpp"
#include "stm32f4/nvic.hpp"
#include "util/clock.hpp"
#include "util/register.hpp"

namespace brio {

// ---- the windows (RM0090 37.4, figure 457) --------------------------------------
//
// Four static banks of 64 MB from 0x6000 0000, the NAND banks at 0x7000 0000 and
// 0x8000 0000, the PC Card at 0x9000 0000, and the two SDRAM banks of 256 MB at
// 0xC000 0000 and 0xD000 0000. A bank the part has not gets 0.

constexpr uint32_t fmc_static_window(uint8_t bank) {
    return (fmc_static_banks() != 0u && bank >= 1u && bank <= 4u)
               ? 0x6000'0000UL + fmc_static_window_bytes * (bank - 1u)
               : 0u;
}

constexpr uint32_t fmc_sdram_window(uint8_t bank) {
    return (fmc_sdram_banks() != 0u && bank >= 1u && bank <= 2u)
               ? 0xC000'0000UL + fmc_sdram_window_bytes * (bank - 1u)
               : 0u;
}

constexpr uint32_t fmc_nand_window(uint8_t bank) {
    return fmc_nand_bank_present(bank) ? 0x7000'0000UL + 0x1000'0000UL * (bank - 2u) : 0u;
}

constexpr uint32_t fmc_pccard_window() { return fmc_pccard_present() ? 0x9000'0000UL : 0u; }

// ---- the table -------------------------------------------------------------------

/// The STM32F4's block (FmcV1Chip): on AHB3, behind FMCEN and FMCRST.
struct Stm32f4Fmc : Stm32f4Chip {
    static constexpr bool present = fmc_present();
    /// The PC Card tells the two versions apart: version 1 alone has it.
    using Regs = std::conditional_t<fmc_pccard_present(), FmcV1Regs, FmcV2Regs>;

    [[gnu::always_inline]] static Regs::Block<Word>& regs() { return block_at<Regs::Block<Word>>(fmc_bank1_base()); }
    static constexpr IRQn_Type irq() { return fmc_irq(); }

    /// Templates for the F410's sake, which has no AHB3 at all: `R` is Rcc, and
    /// the verb is asked of it only where a program calls.
    template <typename R = Rcc>
    static void clock(bool on) {
        R::ahb3_clock(fmc_clock_mask(), on);
    }
    template <typename R = Rcc>
    static bool clock() {
        return R::ahb3_clock(fmc_clock_mask());
    }
    template <typename R = Rcc>
    static void reset() {
        R::ahb3_reset(fmc_reset_mask());
    }

    static constexpr uint32_t static_window(uint8_t bank) { return fmc_static_window(bank); }
    static constexpr uint32_t sdram_window(uint8_t bank) { return fmc_sdram_window(bank); }
    static constexpr uint32_t nand_window(uint8_t bank) { return fmc_nand_window(bank); }
    static constexpr uint32_t pc_card_window() { return fmc_pccard_window(); }

    /// The body is eight NOPs, so one turn is at least eight cycles and the
    /// count is a floor.
    static void spin_at_least(uint32_t cycles) {
        for (uint32_t i = cycles / 8u + 1u; i != 0u; --i) {
            __NOP();
            __NOP();
            __NOP();
            __NOP();
            __NOP();
            __NOP();
            __NOP();
            __NOP();
        }
    }
};

static_assert(FmcV1Chip<Stm32f4Fmc>);
static_assert(Stm32f4Fmc::Regs::has_wrapmod == (fmc_wrapped_burst_mask() != 0u),
              "the part's description and its header agree on WRAPMOD");

// ---- the names a program uses ------------------------------------------------------

using Fmc = FmcV1<Stm32f4Fmc>;
template <uint8_t bank>
using FmcSdram = FmcV1Sdram<Stm32f4Fmc, bank>;
template <uint8_t bank>
using FmcNorPsram = FmcV1NorPsram<Stm32f4Fmc, bank>;
template <uint8_t bank>
using FmcSram = FmcV1Sram<Stm32f4Fmc, bank>;
template <uint8_t bank>
using FmcNor = FmcV1Nor<Stm32f4Fmc, bank>;

/// Whether a StaticConfig fits a bank of this part's block.
constexpr bool static_config_valid(const StaticConfig& c, uint8_t bank) {
    return fmc_v1_static_config_ok(c, bank, Stm32f4Fmc::Regs::has_wrapmod);
}

} // namespace brio
