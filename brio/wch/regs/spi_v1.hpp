/*
 * spi_v1.hpp
 *
 * The registers of WCH's SPI block, version 1: frames of 8 or 16 bits, one
 * buffer each way and no FIFO, a register for the high-speed read of the
 * host, and on some parts the I2S. The CH32V003, the CH32V006, the CH32V203,
 * the CH32V303 and the CH32X035 carry it. This file is the description the
 * driver (brio/wch/spi_v1.hpp), the host's model (brio/host/sim_wch_spi_v1.hpp)
 * and the bench suite are written against, in the words of util/register.hpp.
 *
 * The source is the four reference manuals, whose register sections agree
 * but where this file says so:
 *
 *   CH32FV2x_V3xRM V2.3  20.4  (the CH32V203 and the CH32V303)
 *   CH32V00XRM V1.5      16.3  (the CH32V006)
 *   CH32V003RM V1.9      14.3  (the CH32V003)
 *   CH32X035RM V1.8      16.3  (the CH32X035)
 *
 * The section numbers below are the first one's: 20.4.1 is 16.3.1 and 14.3.1
 * in the others, up to 20.4.7. WCH's device headers were compared with this
 * file field by field (test/wch_registers says how).
 *
 * A PART MAY HAVE LESS than is described: ODEN is the CH32X035's alone, the
 * I2S registers and the two flags of STATR it raises are the CH32V203's and
 * the CH32V303's map, and which instance has an I2S behind them is the
 * datasheet's to say; HSRXEN2 is some CH32V303's. The table of a family
 * (WchSpiV1Chip in brio/wch/spi_v1.hpp) says what its parts have.
 *
 * The locks are the manuals' notes, field by field: "can only be written when
 * SPE is 0" (`disabled`), which for CPOL and CPHA is 20.2.1's "the SPE bit
 * needs to be cleared before configuring the SPI mode"; "cannot be modified
 * during communication" (`idle`); "can only be configured when I2S is
 * disabled" (`i2s_off`).
 */

#pragma once

#include <stddef.h>

#include "util/register.hpp"

namespace brio {

struct WchSpiV1Regs {
    static constexpr Lock disabled{"SPE", 0x00, 1u << 6};
    static constexpr Lock idle{"BSY", 0x08, 1u << 7};
    static constexpr Lock i2s_off{"I2SE", 0x1C, 1u << 10};

    /// Control register 1 (20.4.1).
    struct Ctlr1 {
        static constexpr Field cpha{"CPHA", 0, 1, disabled};
        static constexpr Field cpol{"CPOL", 1, 1, disabled};
        static constexpr Field mstr{"MSTR", 2, 1, idle};
        static constexpr Field br{"BR", 3, 3, idle};              ///< SCK = the bus clock / 2^(BR + 1)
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
        static constexpr Register reg{"CTLR1", 0x00, 0x0000, fields};
    };

    /// Control register 2 (20.4.2). Bits 3 and 4 are reserved: this block has
    /// one frame protocol. ODEN is in the CH32X035's register alone (its
    /// 16.3.2).
    struct Ctlr2 {
        static constexpr Field rxdmaen{"RXDMAEN", 0};
        static constexpr Field txdmaen{"TXDMAEN", 1};
        static constexpr Field ssoe{"SSOE", 2};
        static constexpr Field errie{"ERRIE", 5};
        static constexpr Field rxneie{"RXNEIE", 6};
        static constexpr Field txeie{"TXEIE", 7};
        static constexpr Field oden{"ODEN", 15};                  ///< NSS, SCK and MOSI open drain
        static constexpr Field fields[]{rxdmaen, txdmaen, ssoe, errie, rxneie, txeie, oden};
        static constexpr Register reg{"CTLR2", 0x04, 0x0000, fields};
    };

    /// Status register (20.4.3). OVR, MODF and UDR are cleared by a sequence
    /// of accesses (20.2.7, 20.3.7). The other three manuals print OVR "RW0"
    /// as they print CRCERR; the CH32X035F8U6 keeps it up through a write of
    /// zero, so it is read-only here as 20.4.3 has it.
    struct Statr {
        static constexpr Field rxne{"RXNE", 0, 1, Access::r};
        static constexpr Field txe{"TXE", 1, 1, Access::r};
        static constexpr Field chside{"CHSIDE", 2, 1, Access::r};
        static constexpr Field udr{"UDR", 3, 1, Access::r};
        static constexpr Field crcerr{"CRCERR", 4, 1, Access::rc_w0};
        static constexpr Field modf{"MODF", 5, 1, Access::r};
        static constexpr Field ovr{"OVR", 6, 1, Access::r};
        static constexpr Field bsy{"BSY", 7, 1, Access::r};
        static constexpr Field fields[]{rxne, txe, chside, udr, crcerr, modf, ovr, bsy};
        static constexpr Register reg{"STATR", 0x08, 0x0002, fields};
    };

    /// Data register (20.4.4): one buffer written, another read. A frame of 8
    /// bits is the low byte.
    struct Datar {
        static constexpr Field dr{"DR", 0, 16, Access::port};
        static constexpr Field fields[]{dr};
        static constexpr Register reg{"DATAR", 0x0C, 0x0000, fields};
    };

    /// CRC polynomial register (20.4.5).
    struct Crcr {
        static constexpr Field crcpoly{"CRCPOLY", 0, 16};
        static constexpr Field fields[]{crcpoly};
        static constexpr Register reg{"CRCR", 0x10, 0x0007, fields};
    };

    /// The two checksums as the block computes them (20.4.6, 20.4.7): 8 bits
    /// over frames of 8, 16 over frames of 16.
    struct Rcrcr {
        static constexpr Field rxcrc{"RXCRC", 0, 16, Access::r};
        static constexpr Field fields[]{rxcrc};
        static constexpr Register reg{"RCRCR", 0x14, 0x0000, fields};
    };
    struct Tcrcr {
        static constexpr Field txcrc{"TXCRC", 0, 16, Access::r};
        static constexpr Field fields[]{txcrc};
        static constexpr Register reg{"TCRCR", 0x18, 0x0000, fields};
    };

    /// I2S configuration register (20.4.8).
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

    /// I2S prescaler register (20.4.9): the divider is 2 x I2SDIV + ODD,
    /// I2SDIV never 0 or 1, and it is 0 out of a reset.
    struct I2spr {
        static constexpr Field i2sdiv{"I2SDIV", 0, 8, i2s_off};
        static constexpr Field odd{"ODD", 8, 1, i2s_off};
        static constexpr Field mckoe{"MCKOE", 9, 1, i2s_off};
        static constexpr Field fields[]{i2sdiv, odd, mckoe};
        static constexpr Register reg{"I2SPR", 0x20, 0x0000, fields};
    };

    /// High-speed read register (20.4.10, 16.3.8, 14.3.8). The CH32V00XRM
    /// has HSRXEN readable; the CH32FV2x_V3xRM, the CH32V003RM and the
    /// CH32X035RM have it write-only, and the CH32X035F8U6 reads it 0.
    struct Hscr {
        static constexpr Field hsrxen{"HSRXEN", 0};
        static constexpr Field hsrxen2{"HSRXEN2", 2};
        static constexpr Field fields[]{hsrxen, hsrxen2};
        static constexpr Register reg{"HSCR", 0x24, 0x0000, fields};
    };

    static constexpr Register registers[]{Ctlr1::reg, Ctlr2::reg, Statr::reg,   Datar::reg, Crcr::reg,
                                          Rcrcr::reg, Tcrcr::reg, I2scfgr::reg, I2spr::reg, Hscr::reg};
    static constexpr RegisterBlock block{"spi_v1", 0x28, registers};

    /// The block's map: `Word` is a memory-mapped register on a chip and a
    /// model's word on the host.
    template <typename Word>
    struct Block {
        Word CTLR1;
        Word CTLR2;
        Word STATR;
        Word DATAR;
        Word CRCR;
        Word RCRCR;
        Word TCRCR;
        Word I2SCFGR;
        Word I2SPR;
        Word HSCR;
    };
};

static_assert(well_formed(WchSpiV1Regs::block));
static_assert(WchSpiV1Regs::disabled.mask == WchSpiV1Regs::Ctlr1::spe &&
              WchSpiV1Regs::idle.mask == WchSpiV1Regs::Statr::bsy &&
              WchSpiV1Regs::i2s_off.mask == WchSpiV1Regs::I2scfgr::i2se);
static_assert(offsetof(WchSpiV1Regs::Block<MmioWord>, STATR) == WchSpiV1Regs::Statr::reg.offset &&
              offsetof(WchSpiV1Regs::Block<MmioWord>, DATAR) == WchSpiV1Regs::Datar::reg.offset &&
              offsetof(WchSpiV1Regs::Block<MmioWord>, I2SCFGR) == WchSpiV1Regs::I2scfgr::reg.offset &&
              offsetof(WchSpiV1Regs::Block<MmioWord>, HSCR) == WchSpiV1Regs::Hscr::reg.offset &&
              sizeof(WchSpiV1Regs::Block<MmioWord>) == WchSpiV1Regs::block.size,
              "the map and the description put a register at one offset");

} // namespace brio
