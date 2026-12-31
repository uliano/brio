/*
 * spi_v2.hpp
 *
 * The registers of ST's SPI/I2S block, version 2: frames of 8 or 16 bits,
 * one buffer each way and no FIFO, the TI protocol, the I2S. The STM32F4
 * carries it. This file is the description the driver (brio/st/spi_v2.hpp),
 * the host's model (brio/host/sim_spi_v2.hpp) and the bench suite are
 * written against, in the words of util/register.hpp.
 *
 * The source is the manual: RM0090 Rev 22 section 28.5, whose section
 * numbers are the ones below, and RM0390 Rev 6 section 26.7, the
 * STM32F446's, where 28.5.n is 26.7.n. The device headers and the SVD files
 * of the family were compared with it field by field (test/st_registers
 * says how, and lists where one of them disagrees and which source is
 * right).
 *
 * The two manuals differ in one bit: 26.7.8 has I2SCFGR bit 12, ASTREN,
 * which lets a slave start without the transition of WS, and 28.5.8 keeps
 * it reserved. It is not in the map, so nothing written over this
 * description ever sets it.
 *
 * The locks are the manual's notes, field by field: "should be written only
 * when SPI is disabled" (`disabled`), which for CPOL and CPHA is the note of
 * 28.3.1; "should not be changed when communication is ongoing" (`idle`);
 * "should be configured when the I2S is disabled" (`i2s_off`). SSI, SSM,
 * RXONLY, BIDIOE, BIDIMODE, SSOE, FRF and PCMSYNC carry no such note.
 */

#pragma once

#include <stddef.h>

#include "util/register.hpp"

namespace brio {

struct SpiV2Regs {
    static constexpr Lock disabled{"SPE", 0x00, 1u << 6};
    static constexpr Lock idle{"BSY", 0x08, 1u << 7};
    static constexpr Lock i2s_off{"I2SE", 0x1C, 1u << 10};

    /// Control register 1 (28.5.1). Not used in I2S mode.
    struct Cr1 {
        static constexpr Field cpha{"CPHA", 0, 1, disabled};
        static constexpr Field cpol{"CPOL", 1, 1, disabled};
        static constexpr Field mstr{"MSTR", 2, 1, idle};
        static constexpr Field br{"BR", 3, 3, idle};              ///< SCK = PCLK / 2^(BR + 1)
        static constexpr Field spe{"SPE", 6};
        static constexpr Field lsbfirst{"LSBFIRST", 7, 1, idle};
        static constexpr Field ssi{"SSI", 8};                     ///< the select SSM puts in the pad's place
        static constexpr Field ssm{"SSM", 9};
        static constexpr Field rxonly{"RXONLY", 10};
        static constexpr Field dff{"DFF", 11, 1, disabled};       ///< 0 = frames of 8 bits, 1 = of 16
        static constexpr Field crcnext{"CRCNEXT", 12};
        static constexpr Field crcen{"CRCEN", 13, 1, disabled};
        static constexpr Field bidioe{"BIDIOE", 14};
        static constexpr Field bidimode{"BIDIMODE", 15};
        static constexpr Field fields[]{cpha, cpol, mstr, br,      spe,   lsbfirst, ssi,
                                        ssm,  rxonly, dff, crcnext, crcen, bidioe, bidimode};
        static constexpr Register reg{"CR1", 0x00, 0x0000, fields};
    };

    /// Control register 2 (28.5.2).
    struct Cr2 {
        static constexpr Field rxdmaen{"RXDMAEN", 0};
        static constexpr Field txdmaen{"TXDMAEN", 1};
        static constexpr Field ssoe{"SSOE", 2};
        static constexpr Field frf{"FRF", 4};                     ///< 0 = Motorola, 1 = TI
        static constexpr Field errie{"ERRIE", 5};
        static constexpr Field rxneie{"RXNEIE", 6};
        static constexpr Field txeie{"TXEIE", 7};
        static constexpr Field fields[]{rxdmaen, txdmaen, ssoe, frf, errie, rxneie, txeie};
        static constexpr Register reg{"CR2", 0x04, 0x0000, fields};
    };

    /// Status register (28.5.3). OVR, MODF, UDR and FRE are cleared by a
    /// sequence of accesses, not by a write to the bit (28.3.10, 28.4.8).
    struct Sr {
        static constexpr Field rxne{"RXNE", 0, 1, Access::r};
        static constexpr Field txe{"TXE", 1, 1, Access::r};
        static constexpr Field chside{"CHSIDE", 2, 1, Access::r};
        static constexpr Field udr{"UDR", 3, 1, Access::r};
        static constexpr Field crcerr{"CRCERR", 4, 1, Access::rc_w0};
        static constexpr Field modf{"MODF", 5, 1, Access::r};
        static constexpr Field ovr{"OVR", 6, 1, Access::r};
        static constexpr Field bsy{"BSY", 7, 1, Access::r};
        static constexpr Field fre{"FRE", 8, 1, Access::r};
        static constexpr Field fields[]{rxne, txe, chside, udr, crcerr, modf, ovr, bsy, fre};
        static constexpr Register reg{"SR", 0x08, 0x0002, fields};
    };

    /// Data register (28.5.4): one buffer written, another read. "The
    /// peripheral registers must be accessed by half-words (16 bits) or words
    /// (32 bits)" (28.5): a frame of 8 bits is the low byte of a half-word.
    struct Dr {
        static constexpr Field dr{"DR", 0, 16, Access::port};
        static constexpr Field fields[]{dr};
        static constexpr Register reg{"DR", 0x0C, 0x0000, fields};
    };

    /// CRC polynomial register (28.5.5).
    struct Crcpr {
        static constexpr Field crcpoly{"CRCPOLY", 0, 16};
        static constexpr Field fields[]{crcpoly};
        static constexpr Register reg{"CRCPR", 0x10, 0x0007, fields};
    };

    /// The two checksums as the block computes them (28.5.6, 28.5.7): 8 bits
    /// over frames of 8, 16 over frames of 16.
    struct Rxcrcr {
        static constexpr Field rxcrc{"RXCRC", 0, 16, Access::r};
        static constexpr Field fields[]{rxcrc};
        static constexpr Register reg{"RXCRCR", 0x14, 0x0000, fields};
    };
    struct Txcrcr {
        static constexpr Field txcrc{"TXCRC", 0, 16, Access::r};
        static constexpr Field fields[]{txcrc};
        static constexpr Register reg{"TXCRCR", 0x18, 0x0000, fields};
    };

    /// I2S configuration register (28.5.8).
    struct I2scfgr {
        static constexpr Field chlen{"CHLEN", 0, 1, i2s_off};     ///< 0 = 16 bits, 1 = 32
        static constexpr Field datlen{"DATLEN", 1, 2, i2s_off};
        static constexpr Field ckpol{"CKPOL", 3, 1, i2s_off};
        static constexpr Field i2sstd{"I2SSTD", 4, 2, i2s_off};
        static constexpr Field pcmsync{"PCMSYNC", 7};
        static constexpr Field i2scfg{"I2SCFG", 8, 2, i2s_off};
        static constexpr Field i2se{"I2SE", 10};
        static constexpr Field i2smod{"I2SMOD", 11, 1, disabled};
        static constexpr Field fields[]{chlen, datlen, ckpol, i2sstd, pcmsync, i2scfg, i2se, i2smod};
        static constexpr Register reg{"I2SCFGR", 0x1C, 0x0000, fields};
    };

    /// I2S prescaler register (28.5.9): the divider is 2 x I2SDIV + ODD,
    /// I2SDIV never 0 or 1.
    struct I2spr {
        static constexpr Field i2sdiv{"I2SDIV", 0, 8, i2s_off};
        static constexpr Field odd{"ODD", 8, 1, i2s_off};
        static constexpr Field mckoe{"MCKOE", 9, 1, i2s_off};
        static constexpr Field fields[]{i2sdiv, odd, mckoe};
        static constexpr Register reg{"I2SPR", 0x20, 0x0002, fields};
    };

    static constexpr Register registers[]{Cr1::reg,    Cr2::reg,    Sr::reg,      Dr::reg,   Crcpr::reg,
                                          Rxcrcr::reg, Txcrcr::reg, I2scfgr::reg, I2spr::reg};
    static constexpr RegisterBlock block{"spi_v2", 0x24, registers};

    /// The block's map: `Word` is a memory-mapped register on a chip and a
    /// model's word on the host.
    template <typename Word>
    struct Block {
        Word CR1;
        Word CR2;
        Word SR;
        Word DR;
        Word CRCPR;
        Word RXCRCR;
        Word TXCRCR;
        Word I2SCFGR;
        Word I2SPR;
    };
};

static_assert(well_formed(SpiV2Regs::block));
static_assert(SpiV2Regs::disabled.mask == SpiV2Regs::Cr1::spe && SpiV2Regs::idle.mask == SpiV2Regs::Sr::bsy &&
              SpiV2Regs::i2s_off.mask == SpiV2Regs::I2scfgr::i2se);
static_assert(offsetof(SpiV2Regs::Block<MmioWord>, SR) == SpiV2Regs::Sr::reg.offset &&
              offsetof(SpiV2Regs::Block<MmioWord>, DR) == SpiV2Regs::Dr::reg.offset &&
              offsetof(SpiV2Regs::Block<MmioWord>, I2SCFGR) == SpiV2Regs::I2scfgr::reg.offset &&
              sizeof(SpiV2Regs::Block<MmioWord>) == SpiV2Regs::block.size,
              "the map and the description put a register at one offset");

} // namespace brio
