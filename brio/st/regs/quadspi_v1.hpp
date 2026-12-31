/*
 * quadspi_v1.hpp
 *
 * The registers of ST's Quad-SPI memory interface, version 1, as the
 * STM32F4 carries it: with a FIFO of 32 bytes. This file is the description
 * the driver (brio/st/quadspi_v1.hpp), the host's model
 * (brio/host/sim_quadspi_v1.hpp) and the bench suite are written against,
 * in the words of util/register.hpp. The STM32G4's block is the same with
 * half the FIFO, and its two narrower fields are regs/quadspi_v1_g4.hpp.
 *
 * The source is the manual, RM0386 Rev 6 section 13.5 (STM32F469), whose
 * text is that of RM0390 Rev 6 section 12.5 (STM32F446). The device headers
 * and the SVD files were compared with it field by field
 * (test/st_registers).
 *
 * The lock is the manual's note, field by field: "can be modified only when
 * BUSY = 0". ADDRESS carries another one: a write to it is ignored while
 * BUSY stands, and in memory-mapped mode (13.5.7).
 */

#pragma once

#include <stddef.h>

#include "util/register.hpp"

namespace brio {

struct QuadspiV1Regs {
    static constexpr Lock busy_lock{"BUSY", 0x08, 1u << 5};

    /// The bytes the FIFO holds (13.3.5).
    static constexpr uint8_t fifo_bytes = 32;

    /// Control register (13.5.1).
    struct Cr {
        static constexpr Field en{"EN", 0};
        static constexpr Field abort{"ABORT", 1, 1, Access::rs};
        static constexpr Field dmaen{"DMAEN", 2};
        static constexpr Field tcen{"TCEN", 3, 1, busy_lock};
        static constexpr Field sshift{"SSHIFT", 4, 1, busy_lock};        ///< sample half a cycle later; 0 in DDR mode
        static constexpr Field dfm{"DFM", 6, 1, busy_lock};              ///< two flashes at once
        static constexpr Field fsel{"FSEL", 7, 1, busy_lock};            ///< which flash, with DFM = 0
        static constexpr Field fthres{"FTHRES", 8, 5};                   ///< the threshold's bytes less one
        static constexpr Field teie{"TEIE", 16};
        static constexpr Field tcie{"TCIE", 17};
        static constexpr Field ftie{"FTIE", 18};
        static constexpr Field smie{"SMIE", 19};
        static constexpr Field toie{"TOIE", 20};
        static constexpr Field apms{"APMS", 22, 1, busy_lock};           ///< status polling stops on a match
        static constexpr Field pmm{"PMM", 23, 1, busy_lock};             ///< 0 = every unmasked bit matches, 1 = any
        static constexpr Field prescaler{"PRESCALER", 24, 8, busy_lock}; ///< CLK = clock / (PRESCALER + 1)
        static constexpr Field fields[]{en,   abort, dmaen, tcen, sshift, dfm,  fsel, fthres,
                                        teie, tcie,  ftie,  smie, toie,   apms, pmm,  prescaler};
        static constexpr Register reg{"CR", 0x00, 0x0000'0000, fields};
    };

    /// Device configuration register (13.5.2).
    struct Dcr {
        static constexpr Field ckmode{"CKMODE", 0, 1, busy_lock};        ///< CLK's level while NCS is high
        static constexpr Field csht{"CSHT", 8, 3, busy_lock};            ///< NCS high at least CSHT + 1 cycles
        static constexpr Field fsize{"FSIZE", 16, 5, busy_lock};         ///< the flash holds 2^(FSIZE + 1) bytes
        static constexpr Field fields[]{ckmode, csht, fsize};
        static constexpr Register reg{"DCR", 0x04, 0x0000'0000, fields};
    };

    /// Status register (13.5.3).
    struct Sr {
        static constexpr Field tef{"TEF", 0, 1, Access::r};
        static constexpr Field tcf{"TCF", 1, 1, Access::r};
        static constexpr Field ftf{"FTF", 2, 1, Access::r};
        static constexpr Field smf{"SMF", 3, 1, Access::r};
        static constexpr Field tof{"TOF", 4, 1, Access::r};
        static constexpr Field busy{"BUSY", 5, 1, Access::r};
        static constexpr Field flevel{"FLEVEL", 8, 6, Access::r};        ///< the bytes in the FIFO
        static constexpr Field fields[]{tef, tcf, ftf, smf, tof, busy, flevel};
        static constexpr Register reg{"SR", 0x08, 0x0000'0000, fields};
    };

    /// Flag clear register (13.5.4): each bit at its flag's place in SR.
    struct Fcr {
        static constexpr Field ctef{"CTEF", 0, 1, Access::w};
        static constexpr Field ctcf{"CTCF", 1, 1, Access::w};
        static constexpr Field csmf{"CSMF", 3, 1, Access::w};
        static constexpr Field ctof{"CTOF", 4, 1, Access::w};
        static constexpr Field fields[]{ctef, ctcf, csmf, ctof};
        static constexpr Register reg{"FCR", 0x0C, 0x0000'0000, fields};
    };

    /// Data length register (13.5.5): the bytes of the data phase less one.
    struct Dlr {
        static constexpr Field dl{"DL", 0, 32, busy_lock};
        static constexpr Field fields[]{dl};
        static constexpr Register reg{"DLR", 0x10, 0x0000'0000, fields};
    };

    /// Communication configuration register (13.5.6): the command, phase by
    /// phase. A phase's mode is 0 none, 1 one line, 2 two, 3 four; a size is
    /// the bytes less one.
    struct Ccr {
        static constexpr Field instruction{"INSTRUCTION", 0, 8, busy_lock};
        static constexpr Field imode{"IMODE", 8, 2, busy_lock};
        static constexpr Field admode{"ADMODE", 10, 2, busy_lock};
        static constexpr Field adsize{"ADSIZE", 12, 2, busy_lock};
        static constexpr Field abmode{"ABMODE", 14, 2, busy_lock};
        static constexpr Field absize{"ABSIZE", 16, 2, busy_lock};
        static constexpr Field dcyc{"DCYC", 18, 5, busy_lock};
        static constexpr Field dmode{"DMODE", 24, 2, busy_lock};
        static constexpr Field fmode{"FMODE", 26, 2, busy_lock};         ///< the functional mode, below
        static constexpr Field sioo{"SIOO", 28, 1, busy_lock};
        static constexpr Field dhhc{"DHHC", 30, 1, busy_lock};
        static constexpr Field ddrm{"DDRM", 31, 1, busy_lock};
        static constexpr Field fields[]{instruction, imode, admode, adsize, abmode, absize,
                                        dcyc,        dmode, fmode,  sioo,   dhhc,   ddrm};
        static constexpr Register reg{"CCR", 0x14, 0x0000'0000, fields};

        /// FMODE's codes.
        static constexpr uint32_t indirect_write = 0;
        static constexpr uint32_t indirect_read = 1;
        static constexpr uint32_t status_polling = 2;
        static constexpr uint32_t memory_mapped = 3;
    };

    /// Address register (13.5.7).
    struct Ar {
        static constexpr Field address{"ADDRESS", 0, 32};
        static constexpr Field fields[]{address};
        static constexpr Register reg{"AR", 0x18, 0x0000'0000, fields};
    };

    /// Alternate bytes register (13.5.8).
    struct Abr {
        static constexpr Field alternate{"ALTERNATE", 0, 32, busy_lock};
        static constexpr Field fields[]{alternate};
        static constexpr Register reg{"ABR", 0x1C, 0x0000'0000, fields};
    };

    /// Data register (13.5.9): the way into the FIFO and out of it, by a
    /// byte, a half-word or a word. The width of the access is how many
    /// bytes it moves.
    struct Dr {
        static constexpr Field data{"DATA", 0, 32, Access::port};
        static constexpr Field fields[]{data};
        static constexpr Register reg{"DR", 0x20, 0x0000'0000, fields};
    };

    /// The status polling's mask, match and interval (13.5.10 to 13.5.12).
    struct Psmkr {
        static constexpr Field mask{"MASK", 0, 32, busy_lock};
        static constexpr Field fields[]{mask};
        static constexpr Register reg{"PSMKR", 0x24, 0x0000'0000, fields};
    };
    struct Psmar {
        static constexpr Field match{"MATCH", 0, 32, busy_lock};
        static constexpr Field fields[]{match};
        static constexpr Register reg{"PSMAR", 0x28, 0x0000'0000, fields};
    };
    struct Pir {
        static constexpr Field interval{"INTERVAL", 0, 16, busy_lock};   ///< CLK cycles between two reads
        static constexpr Field fields[]{interval};
        static constexpr Register reg{"PIR", 0x2C, 0x0000'0000, fields};
    };

    /// Low-power time-out register (13.5.13).
    struct Lptr {
        static constexpr Field timeout{"TIMEOUT", 0, 16, busy_lock};
        static constexpr Field fields[]{timeout};
        static constexpr Register reg{"LPTR", 0x30, 0x0000'0000, fields};
    };

    static constexpr Register registers[]{Cr::reg,  Dcr::reg, Sr::reg,    Fcr::reg,   Dlr::reg, Ccr::reg, Ar::reg,
                                          Abr::reg, Dr::reg,  Psmkr::reg, Psmar::reg, Pir::reg, Lptr::reg};
    static constexpr RegisterBlock block{"quadspi_v1", 0x34, registers};

    /// The block's map: `Word` is a memory-mapped register on a chip and a
    /// model's word on the host.
    template <typename Word>
    struct Block {
        Word CR;
        Word DCR;
        Word SR;
        Word FCR;
        Word DLR;
        Word CCR;
        Word AR;
        Word ABR;
        Word DR;
        Word PSMKR;
        Word PSMAR;
        Word PIR;
        Word LPTR;
    };
};

static_assert(well_formed(QuadspiV1Regs::block));
static_assert(QuadspiV1Regs::busy_lock.mask == QuadspiV1Regs::Sr::busy &&
              QuadspiV1Regs::busy_lock.offset == QuadspiV1Regs::Sr::reg.offset);
static_assert(QuadspiV1Regs::fifo_bytes == 1u << QuadspiV1Regs::Cr::fthres.width);
static_assert(offsetof(QuadspiV1Regs::Block<MmioWord>, SR) == QuadspiV1Regs::Sr::reg.offset &&
              offsetof(QuadspiV1Regs::Block<MmioWord>, CCR) == QuadspiV1Regs::Ccr::reg.offset &&
              offsetof(QuadspiV1Regs::Block<MmioWord>, DR) == QuadspiV1Regs::Dr::reg.offset &&
              offsetof(QuadspiV1Regs::Block<MmioWord>, PIR) == QuadspiV1Regs::Pir::reg.offset &&
              sizeof(QuadspiV1Regs::Block<MmioWord>) == QuadspiV1Regs::block.size,
              "the map and the description put a register at one offset");

} // namespace brio
