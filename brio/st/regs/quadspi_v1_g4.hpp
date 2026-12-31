/*
 * quadspi_v1_g4.hpp
 *
 * The registers of ST's Quad-SPI memory interface, version 1, as the
 * STM32G4 carries it: with a FIFO of 16 bytes, so that the threshold and
 * the level are a bit narrower than in regs/quadspi_v1.hpp. All else is that
 * file's, register for register and note for note, and is named from it.
 *
 * The source is RM0440 Rev 9 section 20.5, compared word for word with
 * RM0386 section 13.5, and field by field with the STM32G4's device headers
 * and SVD file (test/st_registers).
 */

#pragma once

#include "st/regs/quadspi_v1.hpp"
#include "util/register.hpp"

namespace brio {

struct QuadspiV1G4Regs {
    static constexpr Lock busy_lock = QuadspiV1Regs::busy_lock;

    /// The bytes the FIFO holds (20.3.5).
    static constexpr uint8_t fifo_bytes = 16;

    /// Control register (20.5.1): FTHRES is four bits, bit 12 is reserved.
    struct Cr : QuadspiV1Regs::Cr {
        static constexpr Field fthres{"FTHRES", 8, 4};
        static constexpr Field fields[]{en,   abort, dmaen, tcen, sshift, dfm,  fsel, fthres,
                                        teie, tcie,  ftie,  smie, toie,   apms, pmm,  prescaler};
        static constexpr Register reg{"CR", 0x00, 0x0000'0000, fields};
    };

    /// Status register (20.5.3): FLEVEL is five bits, bit 13 is reserved.
    struct Sr : QuadspiV1Regs::Sr {
        static constexpr Field flevel{"FLEVEL", 8, 5, Access::r};
        static constexpr Field fields[]{tef, tcf, ftf, smf, tof, busy, flevel};
        static constexpr Register reg{"SR", 0x08, 0x0000'0000, fields};
    };

    using Dcr = QuadspiV1Regs::Dcr;        // 20.5.2
    using Fcr = QuadspiV1Regs::Fcr;        // 20.5.4
    using Dlr = QuadspiV1Regs::Dlr;        // 20.5.5
    using Ccr = QuadspiV1Regs::Ccr;        // 20.5.6
    using Ar = QuadspiV1Regs::Ar;          // 20.5.7
    using Abr = QuadspiV1Regs::Abr;        // 20.5.8
    using Dr = QuadspiV1Regs::Dr;          // 20.5.9
    using Psmkr = QuadspiV1Regs::Psmkr;    // 20.5.10
    using Psmar = QuadspiV1Regs::Psmar;    // 20.5.11
    using Pir = QuadspiV1Regs::Pir;        // 20.5.12
    using Lptr = QuadspiV1Regs::Lptr;      // 20.5.13

    static constexpr Register registers[]{Cr::reg,  Dcr::reg, Sr::reg,    Fcr::reg,   Dlr::reg, Ccr::reg, Ar::reg,
                                          Abr::reg, Dr::reg,  Psmkr::reg, Psmar::reg, Pir::reg, Lptr::reg};
    static constexpr RegisterBlock block{"quadspi_v1_g4", 0x34, registers};

    template <typename Word>
    using Block = QuadspiV1Regs::Block<Word>;
};

static_assert(well_formed(QuadspiV1G4Regs::block));
static_assert(QuadspiV1G4Regs::fifo_bytes == 1u << QuadspiV1G4Regs::Cr::fthres.width);

} // namespace brio
