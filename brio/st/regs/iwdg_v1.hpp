/*
 * iwdg_v1.hpp
 *
 * The registers of ST's independent watchdog, version 1: a 12-bit
 * down-counter on the low-speed internal oscillator, a prescaler, a reload
 * value, and no window. The STM32F4 carries it. This file is the
 * description the driver (brio/st/iwdg_v1.hpp, which drives versions 1, 2
 * and 3), the host's model (brio/host/sim_iwdg_v1.hpp) and the bench suite
 * are written against, in the words of util/register.hpp.
 *
 * The source is the manual: RM0090 Rev 22 section 21.4. The device headers
 * and the SVD files were compared with it field by field
 * (test/st_registers).
 *
 * PR and RLR have two guards. The one a register can hold is their update
 * bit: "PVU bit of IWDG_SR must be reset in order to be able to change the
 * prescaler divider" (21.4.2; 21.4.3 says the same of RVU), and it is each
 * field's lock below. The other is the key: a write counts only after
 * 0x5555 in KR (21.3.2). KR reads as zero, so no bit says whether the door
 * is open, and the model keeps that state itself.
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include "util/register.hpp"

namespace brio {

struct IwdgV1Regs {
    static constexpr Lock pr_updating{"PVU", 0x0C, 1u << 0};
    static constexpr Lock rl_updating{"RVU", 0x0C, 1u << 1};

    /// Key register (21.4.1). It reads as zero.
    struct Kr {
        static constexpr Field key{"KEY", 0, 16, Access::w};
        static constexpr Field fields[]{key};
        static constexpr Register reg{"KR", 0x00, 0x0000, fields};

        static constexpr uint32_t refresh = 0xAAAA;   ///< the counter reloaded, and the registers locked
        static constexpr uint32_t unlock = 0x5555;    ///< the registers open to a write
        static constexpr uint32_t start = 0xCCCC;     ///< the watchdog started, and the registers locked
        static constexpr uint32_t lock = 0x0000;      ///< any other value locks them
    };

    /// Prescaler register (21.4.2): the oscillator divided by 4 << PR, and
    /// by 256 for codes 6 and 7 both.
    struct Pr {
        static constexpr Field pr{"PR", 0, 3, pr_updating};
        static constexpr Field fields[]{pr};
        static constexpr Register reg{"PR", 0x04, 0x0000, fields};
    };

    /// Reload register (21.4.3).
    struct Rlr {
        static constexpr Field rl{"RL", 0, 12, rl_updating};
        static constexpr Field fields[]{rl};
        static constexpr Register reg{"RLR", 0x08, 0x0FFF, fields};
    };

    /// Status register (21.4.4): a bit stands while the register's new
    /// value crosses into the counter's clock domain.
    struct Sr {
        static constexpr Field pvu{"PVU", 0, 1, Access::r};
        static constexpr Field rvu{"RVU", 1, 1, Access::r};
        static constexpr Field fields[]{pvu, rvu};
        static constexpr Register reg{"SR", 0x0C, 0x0000, fields};
        static constexpr uint32_t updating = pvu.mask | rvu.mask;
    };

    static constexpr Register registers[]{Kr::reg, Pr::reg, Rlr::reg, Sr::reg};
    static constexpr RegisterBlock block{"iwdg_v1", 0x10, registers};

    /// The block's map: `Word` is a memory-mapped register on a chip and a
    /// model's word on the host.
    template <typename Word>
    struct Block {
        Word KR;
        Word PR;
        Word RLR;
        Word SR;
    };
};

static_assert(well_formed(IwdgV1Regs::block));
static_assert(IwdgV1Regs::pr_updating.mask == IwdgV1Regs::Sr::pvu && IwdgV1Regs::rl_updating.mask == IwdgV1Regs::Sr::rvu);
static_assert(offsetof(IwdgV1Regs::Block<MmioWord>, SR) == IwdgV1Regs::Sr::reg.offset &&
                  sizeof(IwdgV1Regs::Block<MmioWord>) == IwdgV1Regs::block.size,
              "the map and the description put a register at one offset");

} // namespace brio
