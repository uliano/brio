/*
 * crc_v1.hpp
 *
 * The registers of ST's CRC calculation unit, version 1: one fixed
 * polynomial, a data register, a byte of storage and a reset bit. The
 * STM32F4 carries it. This file is the description the driver
 * (brio/st/crc_v1.hpp), the host's model (brio/host/sim_crc_v1.hpp) and the
 * suite are written against, in the words of util/register.hpp.
 *
 * The source is the manual, the same three registers in four copies: RM0390
 * Rev 6, RM0090, RM0383 and RM0386, section 4.4 in each. "The CRC registers
 * have to be accessed by words (32 bits)."
 */

#pragma once

#include <stddef.h>

#include "util/register.hpp"

namespace brio {

struct CrcV1Regs {
    /// Data register (4.4.1): a write feeds a word, a read gives the running
    /// result.
    struct Dr {
        static constexpr Field dr{"DR", 0, 32, Access::port};
        static constexpr Field fields[]{dr};
        static constexpr Register reg{"DR", 0x00, 0xFFFF'FFFF, fields};
    };

    /// Independent data register (4.4.2): a byte of storage the unit never
    /// looks at and CR.RESET does not touch.
    struct Idr {
        static constexpr Field idr{"IDR", 0, 8};
        static constexpr Field fields[]{idr};
        static constexpr Register reg{"IDR", 0x04, 0x0000'0000, fields};
    };

    /// Control register (4.4.3).
    struct Cr {
        static constexpr Field reset{"RESET", 0, 1, Access::w};   ///< DR to 0xFFFFFFFF; clears itself
        static constexpr Field fields[]{reset};
        static constexpr Register reg{"CR", 0x08, 0x0000'0000, fields};
    };

    static constexpr Register registers[]{Dr::reg, Idr::reg, Cr::reg};
    static constexpr RegisterBlock block{"crc_v1", 0x0C, registers};

    /// The block's map: `Word` is a memory-mapped register on a chip and a
    /// model's word on the host.
    template <typename Word>
    struct Block {
        Word DR;
        Word IDR;
        Word CR;
    };
};

static_assert(well_formed(CrcV1Regs::block));
static_assert(offsetof(CrcV1Regs::Block<MmioWord>, IDR) == CrcV1Regs::Idr::reg.offset &&
              offsetof(CrcV1Regs::Block<MmioWord>, CR) == CrcV1Regs::Cr::reg.offset &&
              sizeof(CrcV1Regs::Block<MmioWord>) == CrcV1Regs::block.size,
              "the map and the description put a register at one offset");

} // namespace brio
