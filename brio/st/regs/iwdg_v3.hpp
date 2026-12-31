/*
 * iwdg_v3.hpp
 *
 * The registers of ST's independent watchdog, version 3: version 2
 * (iwdg_v2.hpp) with an early interrupt (the register EWCR, its update bit
 * EWU and its flag EWIF), a bit that says the watchdog runs (ONF), and a
 * prescaler of four bits that reaches 1024. The STM32H5 carries it, and
 * brio/st/iwdg_v1.hpp drives it.
 *
 * The source is the manual: RM0481 Rev 5 section 49.7. The device headers
 * and the SVD file were compared with it field by field
 * (test/st_registers).
 *
 * The locks are the update bits, and the key is the model's, as
 * iwdg_v1.hpp says. EWIC carries no lock: the manual ties the update bit to
 * EWIE and EWIT alone (49.7.4).
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include "util/register.hpp"

namespace brio {

struct IwdgV3Regs {
    static constexpr Lock pr_updating{"PVU", 0x0C, 1u << 0};
    static constexpr Lock rl_updating{"RVU", 0x0C, 1u << 1};
    static constexpr Lock win_updating{"WVU", 0x0C, 1u << 2};
    static constexpr Lock ewi_updating{"EWU", 0x0C, 1u << 3};

    /// Key register (49.7.1). It reads as zero.
    struct Kr {
        static constexpr Field key{"KEY", 0, 16, Access::w};
        static constexpr Field fields[]{key};
        static constexpr Register reg{"KR", 0x00, 0x0000, fields};

        static constexpr uint32_t refresh = 0xAAAA;   ///< the counter reloaded, and the registers locked
        static constexpr uint32_t unlock = 0x5555;    ///< the registers open to a write
        static constexpr uint32_t start = 0xCCCC;     ///< the watchdog started, and the registers locked
        static constexpr uint32_t lock = 0x0000;      ///< any other value locks them
    };

    /// Prescaler register (49.7.2): the oscillator divided by 4 << PR, and
    /// by 1024 for every code from 8 up.
    struct Pr {
        static constexpr Field pr{"PR", 0, 4, pr_updating};
        static constexpr Field fields[]{pr};
        static constexpr Register reg{"PR", 0x04, 0x0000, fields};
    };

    /// Reload register (49.7.3): "not recommended" below 2.
    struct Rlr {
        static constexpr Field rl{"RL", 0, 12, rl_updating};
        static constexpr Field fields[]{rl};
        static constexpr Register reg{"RLR", 0x08, 0x0FFF, fields};
    };

    /// Status register (49.7.4). ONF is 1 out of reset where the option
    /// bytes choose the hardware watchdog; the value here is the software
    /// one's.
    struct Sr {
        static constexpr Field pvu{"PVU", 0, 1, Access::r};
        static constexpr Field rvu{"RVU", 1, 1, Access::r};
        static constexpr Field wvu{"WVU", 2, 1, Access::r};
        static constexpr Field ewu{"EWU", 3, 1, Access::r};
        static constexpr Field onf{"ONF", 8, 1, Access::r};
        static constexpr Field ewif{"EWIF", 14, 1, Access::r};   ///< cleared through EWCR.EWIC
        static constexpr Field fields[]{pvu, rvu, wvu, ewu, onf, ewif};
        static constexpr Register reg{"SR", 0x0C, 0x0000, fields};
        static constexpr uint32_t updating = pvu.mask | rvu.mask | wvu.mask | ewu.mask;
    };

    /// Window register (49.7.5): a refresh is legal below WIN + 1 and
    /// above 1.
    struct Winr {
        static constexpr Field win{"WIN", 0, 12, win_updating};
        static constexpr Field fields[]{win};
        static constexpr Register reg{"WINR", 0x10, 0x0FFF, fields};
    };

    /// Early wake-up interrupt register (49.7.6): the interrupt comes when
    /// the counter is at or below EWIT - 1, and EWIT "must be bigger than 1".
    struct Ewcr {
        static constexpr Field ewit{"EWIT", 0, 12, ewi_updating};
        static constexpr Field ewic{"EWIC", 14, 1, Access::w};
        static constexpr Field ewie{"EWIE", 15, 1, ewi_updating};
        static constexpr Field fields[]{ewit, ewic, ewie};
        static constexpr Register reg{"EWCR", 0x14, 0x0000, fields};
    };

    static constexpr Register registers[]{Kr::reg, Pr::reg, Rlr::reg, Sr::reg, Winr::reg, Ewcr::reg};
    static constexpr RegisterBlock block{"iwdg_v3", 0x18, registers};

    /// The block's map: `Word` is a memory-mapped register on a chip and a
    /// model's word on the host.
    template <typename Word>
    struct Block {
        Word KR;
        Word PR;
        Word RLR;
        Word SR;
        Word WINR;
        Word EWCR;
    };
};

static_assert(well_formed(IwdgV3Regs::block));
static_assert(IwdgV3Regs::pr_updating.mask == IwdgV3Regs::Sr::pvu &&
              IwdgV3Regs::rl_updating.mask == IwdgV3Regs::Sr::rvu &&
              IwdgV3Regs::win_updating.mask == IwdgV3Regs::Sr::wvu &&
              IwdgV3Regs::ewi_updating.mask == IwdgV3Regs::Sr::ewu);
static_assert(offsetof(IwdgV3Regs::Block<MmioWord>, SR) == IwdgV3Regs::Sr::reg.offset &&
                  offsetof(IwdgV3Regs::Block<MmioWord>, WINR) == IwdgV3Regs::Winr::reg.offset &&
                  offsetof(IwdgV3Regs::Block<MmioWord>, EWCR) == IwdgV3Regs::Ewcr::reg.offset &&
                  sizeof(IwdgV3Regs::Block<MmioWord>) == IwdgV3Regs::block.size,
              "the map and the description put a register at one offset");

} // namespace brio
