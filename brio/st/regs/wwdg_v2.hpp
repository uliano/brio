/*
 * wwdg_v2.hpp
 *
 * The registers of ST's system window watchdog, version 2: version 1
 * (wwdg_v1.hpp) with a prescaler of three bits, WDGTB at 13:11 of CFR. The
 * STM32G0, the STM32G4 and the STM32H5 carry it, and brio/st/wwdg_v1.hpp
 * drives it.
 *
 * The source is the manual, read in three copies that agree: RM0444 Rev 6
 * section 29.5 (STM32G0), RM0440 Rev 9 section 36.5 (STM32G4) and RM0481
 * Rev 5 section 50.6 (STM32H5); section numbers below are RM0444's. The
 * device headers and the SVD files of the three families were compared with
 * it field by field (test/st_registers).
 *
 * No field has a lock: the chapter lets every register be written at any
 * time. T is a counter: what is read is not what was written.
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include "util/register.hpp"

namespace brio {

struct WwdgV2Regs {
    /// Control register (29.5.1).
    struct Cr {
        static constexpr Field t{"T", 0, 7};
        static constexpr Field wdga{"WDGA", 7, 1, Access::rs};   ///< cleared by a reset alone
        static constexpr Field fields[]{t, wdga};
        static constexpr Register reg{"CR", 0x00, 0x007F, fields};
        /// The counter's top bit: a reset comes when it falls.
        static constexpr uint32_t t6 = 0x40;
    };

    /// Configuration register (29.5.2).
    struct Cfr {
        static constexpr Field w{"W", 0, 7};
        static constexpr Field ewi{"EWI", 9, 1, Access::rs};     ///< cleared by a reset alone
        static constexpr Field wdgtb{"WDGTB", 11, 3};            ///< the counter steps every 4096 << WDGTB bus cycles
        static constexpr Field fields[]{w, ewi, wdgtb};
        static constexpr Register reg{"CFR", 0x04, 0x007F, fields};
    };

    /// Status register (29.5.3).
    struct Sr {
        static constexpr Field ewif{"EWIF", 0, 1, Access::rc_w0};
        static constexpr Field fields[]{ewif};
        static constexpr Register reg{"SR", 0x08, 0x0000, fields};
    };

    static constexpr Register registers[]{Cr::reg, Cfr::reg, Sr::reg};
    static constexpr RegisterBlock block{"wwdg_v2", 0x0C, registers};

    /// The block's map: `Word` is a memory-mapped register on a chip and a
    /// model's word on the host.
    template <typename Word>
    struct Block {
        Word CR;
        Word CFR;
        Word SR;
    };
};

static_assert(well_formed(WwdgV2Regs::block));
static_assert(offsetof(WwdgV2Regs::Block<MmioWord>, SR) == WwdgV2Regs::Sr::reg.offset &&
                  sizeof(WwdgV2Regs::Block<MmioWord>) == WwdgV2Regs::block.size,
              "the map and the description put a register at one offset");

} // namespace brio
