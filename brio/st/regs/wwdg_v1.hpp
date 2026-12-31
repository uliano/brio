/*
 * wwdg_v1.hpp
 *
 * The registers of ST's system window watchdog, version 1: a 7-bit
 * down-counter on the bus clock, a window, an early interrupt, and a
 * prescaler of two bits, WDGTB at 8:7 of CFR. The STM32F4 carries it. This
 * file is the description the driver (brio/st/wwdg_v1.hpp, which drives
 * versions 1 and 2), the host's model (brio/host/sim_wwdg_v1.hpp) and the
 * bench suite are written against, in the words of util/register.hpp.
 *
 * The source is the manual: RM0090 Rev 22 section 22.6. The device headers
 * and the SVD files were compared with it field by field
 * (test/st_registers).
 *
 * No field has a lock: the chapter lets every register be written at any
 * time. T is a counter: what is read is not what was written.
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include "util/register.hpp"

namespace brio {

struct WwdgV1Regs {
    /// Control register (22.6.1).
    struct Cr {
        static constexpr Field t{"T", 0, 7};
        static constexpr Field wdga{"WDGA", 7, 1, Access::rs};   ///< cleared by a reset alone
        static constexpr Field fields[]{t, wdga};
        static constexpr Register reg{"CR", 0x00, 0x007F, fields};
        /// The counter's top bit: a reset comes when it falls.
        static constexpr uint32_t t6 = 0x40;
    };

    /// Configuration register (22.6.2).
    struct Cfr {
        static constexpr Field w{"W", 0, 7};
        static constexpr Field wdgtb{"WDGTB", 7, 2};             ///< the counter steps every 4096 << WDGTB bus cycles
        static constexpr Field ewi{"EWI", 9, 1, Access::rs};     ///< cleared by a reset alone
        static constexpr Field fields[]{w, wdgtb, ewi};
        static constexpr Register reg{"CFR", 0x04, 0x007F, fields};
    };

    /// Status register (22.6.3).
    struct Sr {
        static constexpr Field ewif{"EWIF", 0, 1, Access::rc_w0};
        static constexpr Field fields[]{ewif};
        static constexpr Register reg{"SR", 0x08, 0x0000, fields};
    };

    static constexpr Register registers[]{Cr::reg, Cfr::reg, Sr::reg};
    static constexpr RegisterBlock block{"wwdg_v1", 0x0C, registers};

    /// The block's map: `Word` is a memory-mapped register on a chip and a
    /// model's word on the host.
    template <typename Word>
    struct Block {
        Word CR;
        Word CFR;
        Word SR;
    };
};

static_assert(well_formed(WwdgV1Regs::block));
static_assert(offsetof(WwdgV1Regs::Block<MmioWord>, SR) == WwdgV1Regs::Sr::reg.offset &&
                  sizeof(WwdgV1Regs::Block<MmioWord>) == WwdgV1Regs::block.size,
              "the map and the description put a register at one offset");

} // namespace brio
