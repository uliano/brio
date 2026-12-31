/*
 * comp_v2.hpp
 *
 * The register of ST's analog comparator, version 2: version 1
 * (comp_v1.hpp) without the window and the choice of speed, with eight
 * steps of hysteresis, a blanking source chosen by number, and two bits
 * that power the divider of the internal reference. The STM32G4 carries it,
 * and brio/st/comp_v1.hpp drives it.
 *
 * The source is the manual: RM0440 Rev 9 section 24.6.1, which gives one
 * register for the seven comparators; this describes one of them. The
 * device headers and the SVD file were compared with it field by field
 * (test/st_registers).
 *
 * The lock is the manual's: LOCK "causes the whole register to become
 * read-only, including the COMPx LOCK bit", and "the write protection can
 * only be removed by an MCU reset" (24.3.4).
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include "util/register.hpp"

namespace brio {

struct CompV2Regs {
    static constexpr Lock locked{"LOCK", 0x00, 1u << 31};

    /// Control and status register (24.6.1, COMP_CxCSR there).
    struct Csr {
        static constexpr Field en{"EN", 0, 1, locked};
        static constexpr Field inmsel{"INMSEL", 4, 3, locked};
        static constexpr Field inpsel{"INPSEL", 8, 1, locked};
        static constexpr Field polarity{"POL", 15, 1, locked};
        static constexpr Field hyst{"HYST", 16, 3, locked};
        /// The blanking source's number, a list of its own for each
        /// comparator (table 201); 0 is none.
        static constexpr Field blanksel{"BLANKSEL", 19, 3, locked};
        static constexpr Field brgen{"BRGEN", 22, 1, locked};
        static constexpr Field scalen{"SCALEN", 23, 1, locked};
        static constexpr Field value{"VALUE", 30, 1, Access::r};
        static constexpr Field lock{"LOCK", 31, 1, locked};
        static constexpr Field fields[]{en, inmsel, inpsel, polarity, hyst, blanksel, brgen, scalen, value, lock};
        static constexpr Register reg{"CSR", 0x00, 0x0000, fields};
    };

    static constexpr Register registers[]{Csr::reg};
    static constexpr RegisterBlock block{"comp_v2", 0x04, registers};

    /// One comparator's register: `Word` is a memory-mapped register on a
    /// chip and a model's word on the host.
    template <typename Word>
    struct Block {
        Word CSR;
    };
};

static_assert(well_formed(CompV2Regs::block));
static_assert(CompV2Regs::locked.mask == CompV2Regs::Csr::lock);
static_assert(offsetof(CompV2Regs::Block<MmioWord>, CSR) == CompV2Regs::Csr::reg.offset &&
                  sizeof(CompV2Regs::Block<MmioWord>) == CompV2Regs::block.size,
              "the map and the description put a register at one offset");

} // namespace brio
