/*
 * crc_v3.hpp
 *
 * The registers of ST's CRC calculation unit, version 3: the one with a
 * programmable polynomial of 7, 8, 16 or 32 bits, a programmable initial
 * value and the bit reversal of its input and output. The STM32G0, the
 * STM32G4 and the STM32H5 carry it. This file is the description the driver
 * (brio/st/crc_v3.hpp), the host's model (brio/host/sim_crc_v3.hpp) and the
 * suite are written against, in the words of util/register.hpp.
 *
 * The source is the manual, read in three copies: RM0444 Rev 6 section 14.4
 * (STM32G0) and RM0440 Rev 9 section 16.4 (STM32G4), which agree word for
 * word, and RM0481 section 19.5 (STM32H5), which adds three bits. Section
 * numbers below are RM0481's; 19.5.n is 14.4.n and 16.4.n.
 *
 * THREE BITS ARE NOT ON EVERY PART. "The byte or half word swapping features
 * controlled by RTYPE_x bits in CRC_CR are only present for STM32H543/553xx
 * devices" (19.3); the device headers of the STM32H5E4, H5E5, H5F4 and H5F5
 * declare them too. Everywhere else bits 8 to 10 of CRC_CR are reserved,
 * REV_OUT is bit 7 alone, and software leaves them at zero. The description
 * is the fullest one; the chip's table says which a part has
 * (has_reverse_type), and the model holds a driver to it.
 *
 * The one rule of time is not a lock on a bit, so no field carries it: "if a
 * CRC calculation is ongoing, the application must either reset it or perform
 * a CRC_DR read before changing the polynomial" (19.4.3), its size included.
 */

#pragma once

#include <stddef.h>

#include "util/register.hpp"

namespace brio {

struct CrcV3Regs {
    /// Data register (19.5.1): a write feeds the calculation, a read gives
    /// its running result. The one register that takes narrow accesses, "by
    /// words, right-aligned half-words and right-aligned bytes" (19.5); the
    /// width of a write is how many bits it feeds.
    struct Dr {
        static constexpr Field dr{"DR", 0, 32, Access::port};
        static constexpr Field fields[]{dr};
        static constexpr Register reg{"DR", 0x00, 0xFFFF'FFFF, fields};
    };

    /// Independent data register (19.5.2): 32 bits of storage the unit never
    /// looks at and CR.RESET does not touch.
    struct Idr {
        static constexpr Field idr{"IDR", 0, 32};
        static constexpr Field fields[]{idr};
        static constexpr Register reg{"IDR", 0x04, 0x0000'0000, fields};
    };

    /// Control register (19.5.3).
    struct Cr {
        static constexpr Field reset{"RESET", 0, 1, Access::rs};   ///< DR takes CRC_INIT
        static constexpr Field polysize{"POLYSIZE", 3, 2};         ///< 32, 16, 8, 7 bits
        static constexpr Field rev_in{"REV_IN", 5, 2};             ///< none, by byte, by half-word, by word
        static constexpr Field rev_out{"REV_OUT", 7, 2};           ///< 1 = bit-reversed; bit 8 with RTYPE alone
        static constexpr Field rtype_in{"RTYPE_IN", 9};            ///< REV_IN moves half-words or bytes, not bits
        static constexpr Field rtype_out{"RTYPE_OUT", 10};         ///< the same for REV_OUT
        static constexpr Field fields[]{reset, polysize, rev_in, rev_out, rtype_in, rtype_out};
        static constexpr Register reg{"CR", 0x08, 0x0000'0000, fields};
    };

    /// Initial value (19.5.4): written to DR by CR.RESET, and by a write to
    /// this register itself (19.4.3).
    struct Init {
        static constexpr Field init{"CRC_INIT", 0, 32};
        static constexpr Field fields[]{init};
        static constexpr Register reg{"INIT", 0x10, 0xFFFF'FFFF, fields};
    };

    /// Polynomial (19.5.5), in the least significant bits of its size, the
    /// highest term implied; odd ones only (19.4.3).
    struct Pol {
        static constexpr Field pol{"POL", 0, 32};
        static constexpr Field fields[]{pol};
        static constexpr Register reg{"POL", 0x14, 0x04C1'1DB7, fields};
    };

    static constexpr Register registers[]{Dr::reg, Idr::reg, Cr::reg, Init::reg, Pol::reg};
    static constexpr RegisterBlock block{"crc_v3", 0x18, registers};

    /// The block's map: `Word` is a memory-mapped register on a chip and a
    /// model's word on the host.
    template <typename Word>
    struct Block {
        Word DR;
        Word IDR;
        Word CR;
        Word reserved0;
        Word INIT;
        Word POL;
    };
};

static_assert(well_formed(CrcV3Regs::block));
static_assert(offsetof(CrcV3Regs::Block<MmioWord>, CR) == CrcV3Regs::Cr::reg.offset &&
              offsetof(CrcV3Regs::Block<MmioWord>, INIT) == CrcV3Regs::Init::reg.offset &&
              offsetof(CrcV3Regs::Block<MmioWord>, POL) == CrcV3Regs::Pol::reg.offset &&
              sizeof(CrcV3Regs::Block<MmioWord>) == CrcV3Regs::block.size,
              "the map and the description put a register at one offset");

} // namespace brio
