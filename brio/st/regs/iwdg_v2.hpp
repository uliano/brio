/*
 * iwdg_v2.hpp
 *
 * The registers of ST's independent watchdog, version 2: version 1
 * (iwdg_v1.hpp) with a window, the register WINR and its update bit WVU.
 * The STM32G0 and the STM32G4 carry it, and brio/st/iwdg_v1.hpp drives it.
 *
 * The source is the manual, read in two copies that agree: RM0444 Rev 6
 * section 28.4 (STM32G0) and RM0440 Rev 9 section 35.4 (STM32G4); section
 * numbers below are RM0444's, and RM0440's 35.4.n is 28.4.n. The device
 * headers and the SVD files of both families were compared with it field by
 * field (test/st_registers).
 *
 * The locks are the update bits, and the key is the model's, as
 * iwdg_v1.hpp says.
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include "util/register.hpp"

namespace brio {

struct IwdgV2Regs {
    static constexpr Lock pr_updating{"PVU", 0x0C, 1u << 0};
    static constexpr Lock rl_updating{"RVU", 0x0C, 1u << 1};
    static constexpr Lock win_updating{"WVU", 0x0C, 1u << 2};

    /// Key register (28.4.1). It reads as zero.
    struct Kr {
        static constexpr Field key{"KEY", 0, 16, Access::w};
        static constexpr Field fields[]{key};
        static constexpr Register reg{"KR", 0x00, 0x0000, fields};

        static constexpr uint32_t refresh = 0xAAAA;   ///< the counter reloaded, and the registers locked
        static constexpr uint32_t unlock = 0x5555;    ///< the registers open to a write
        static constexpr uint32_t start = 0xCCCC;     ///< the watchdog started, and the registers locked
        static constexpr uint32_t lock = 0x0000;      ///< any other value locks them
    };

    /// Prescaler register (28.4.2): the oscillator divided by 4 << PR, and
    /// by 256 for codes 6 and 7 both.
    struct Pr {
        static constexpr Field pr{"PR", 0, 3, pr_updating};
        static constexpr Field fields[]{pr};
        static constexpr Register reg{"PR", 0x04, 0x0000, fields};
    };

    /// Reload register (28.4.3).
    struct Rlr {
        static constexpr Field rl{"RL", 0, 12, rl_updating};
        static constexpr Field fields[]{rl};
        static constexpr Register reg{"RLR", 0x08, 0x0FFF, fields};
    };

    /// Status register (28.4.4): a bit stands while the register's new
    /// value crosses into the counter's clock domain.
    struct Sr {
        static constexpr Field pvu{"PVU", 0, 1, Access::r};
        static constexpr Field rvu{"RVU", 1, 1, Access::r};
        static constexpr Field wvu{"WVU", 2, 1, Access::r};
        static constexpr Field fields[]{pvu, rvu, wvu};
        static constexpr Register reg{"SR", 0x0C, 0x0000, fields};
        static constexpr uint32_t updating = pvu.mask | rvu.mask | wvu.mask;
    };

    /// Window register (28.4.5): a refresh with the counter above it is a
    /// reset.
    struct Winr {
        static constexpr Field win{"WIN", 0, 12, win_updating};
        static constexpr Field fields[]{win};
        static constexpr Register reg{"WINR", 0x10, 0x0FFF, fields};
    };

    static constexpr Register registers[]{Kr::reg, Pr::reg, Rlr::reg, Sr::reg, Winr::reg};
    static constexpr RegisterBlock block{"iwdg_v2", 0x14, registers};

    /// The block's map: `Word` is a memory-mapped register on a chip and a
    /// model's word on the host.
    template <typename Word>
    struct Block {
        Word KR;
        Word PR;
        Word RLR;
        Word SR;
        Word WINR;
    };
};

static_assert(well_formed(IwdgV2Regs::block));
static_assert(IwdgV2Regs::pr_updating.mask == IwdgV2Regs::Sr::pvu &&
              IwdgV2Regs::rl_updating.mask == IwdgV2Regs::Sr::rvu &&
              IwdgV2Regs::win_updating.mask == IwdgV2Regs::Sr::wvu);
static_assert(offsetof(IwdgV2Regs::Block<MmioWord>, SR) == IwdgV2Regs::Sr::reg.offset &&
                  offsetof(IwdgV2Regs::Block<MmioWord>, WINR) == IwdgV2Regs::Winr::reg.offset &&
                  sizeof(IwdgV2Regs::Block<MmioWord>) == IwdgV2Regs::block.size,
              "the map and the description put a register at one offset");

} // namespace brio
