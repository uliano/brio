/*
 * comp_v1.hpp
 *
 * The register of ST's analog comparator, version 1: one word a comparator,
 * which chooses the two inputs, the hysteresis, the speed, the polarity and
 * the blanking, and reads the output. The STM32G0 carries it, and
 * brio/st/comp_v1.hpp drives it together with version 2 (comp_v2.hpp).
 *
 * The source is the manual: RM0444 Rev 6 sections 18.6.1 to 18.6.3, which
 * give each comparator's register with the same fields; this describes one
 * of them. The device headers and the SVD files were compared with it field
 * by field (test/st_registers).
 *
 * The lock is the manual's: LOCK "causes the whole register to become
 * read-only, including the COMPx LOCK bit", and "the write protection can
 * only be reset by a MCU reset" (18.3.4).
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include "util/register.hpp"

namespace brio {

struct CompV1Regs {
    static constexpr Lock locked{"LOCK", 0x00, 1u << 31};

    /// Control and status register (18.6.1).
    struct Csr {
        static constexpr Field en{"EN", 0, 1, locked};
        static constexpr Field inmsel{"INMSEL", 4, 4, locked};
        static constexpr Field inpsel{"INPSEL", 8, 2, locked};
        static constexpr Field winmode{"WINMODE", 11, 1, locked};
        static constexpr Field winout{"WINOUT", 14, 1, locked};
        static constexpr Field polarity{"POLARITY", 15, 1, locked};
        static constexpr Field hyst{"HYST", 16, 2, locked};
        static constexpr Field pwrmode{"PWRMODE", 18, 2, locked};
        /// One bit per blanking source, and any number of them together.
        static constexpr Field blanksel{"BLANKSEL", 20, 5, locked};
        static constexpr Field value{"VALUE", 30, 1, Access::r};
        static constexpr Field lock{"LOCK", 31, 1, locked};
        static constexpr Field fields[]{en, inmsel, inpsel, winmode, winout, polarity, hyst, pwrmode, blanksel,
                                        value, lock};
        static constexpr Register reg{"CSR", 0x00, 0x0000, fields};
    };

    static constexpr Register registers[]{Csr::reg};
    static constexpr RegisterBlock block{"comp_v1", 0x04, registers};

    /// One comparator's register: `Word` is a memory-mapped register on a
    /// chip and a model's word on the host.
    template <typename Word>
    struct Block {
        Word CSR;
    };
};

static_assert(well_formed(CompV1Regs::block));
static_assert(CompV1Regs::locked.mask == CompV1Regs::Csr::lock);
static_assert(offsetof(CompV1Regs::Block<MmioWord>, CSR) == CompV1Regs::Csr::reg.offset &&
                  sizeof(CompV1Regs::Block<MmioWord>) == CompV1Regs::block.size,
              "the map and the description put a register at one offset");

} // namespace brio
