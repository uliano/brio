/*
 * spi_v5.hpp
 *
 * The registers of ST's SPI/I2S block, version 5: the one whose
 * transaction has a length of its own (TSIZE), whose bus clock is divided
 * from a kernel clock, and whose frames run from 4 to 32 bits over a byte
 * FIFO each way. The STM32H5 carries it. This file is the description the
 * driver (brio/st/spi_v5.hpp), the host's model (brio/host/sim_spi_v5.hpp)
 * and the bench suite are written against, in the words of
 * util/register.hpp.
 *
 * The source is the manual, RM0481 Rev 5 section 58.11 (STM32H5). The
 * device headers and the SVD files of the family were compared with it
 * field by field (test/st_registers says how, and lists where one of them
 * disagrees and which source is right).
 *
 * THE INSTANCES ARE NOT ALIKE (58.3, table 645). An instance limited to
 * 16-bit frames reserves DSIZE's and CRCSIZE's top bit and the upper half
 * of CRCPOLY, TXCRC, RXCRC and UDRDR, and its FIFOs hold half the bytes.
 * The description is the full instance's; which one is which is a fact of
 * the chip's table.
 *
 * The lock is the block's own: SPE = 1 write-protects CFG1, CFG2, CRCPOLY,
 * UDRDR and IOLOCK in hardware (58.11.1, SPE), and TSIZE, HDDIR and
 * I2SCFGR are to be written only then (58.11.2, 58.4.4, 58.11.14). IOLOCK
 * protects CFG2 a second time, which a field here cannot say: its lock is
 * the one register bit that always applies.
 */

#pragma once

#include <stddef.h>

#include "util/register.hpp"

namespace brio {

struct SpiV5Regs {
    static constexpr Lock disabled{"SPE", 0x00, 1u << 0};

    /// Control register 1 (58.11.1). A mode fault clears SPE and IOLOCK.
    struct Cr1 {
        static constexpr Field spe{"SPE", 0};
        static constexpr Field masrx{"MASRX", 8};                 ///< the host suspends on a full receive FIFO
        static constexpr Field cstart{"CSTART", 9, 1, Access::rs};
        static constexpr Field csusp{"CSUSP", 10, 1, Access::w};
        static constexpr Field hddir{"HDDIR", 11, 1, disabled};   ///< one line: 0 = receive, 1 = transmit
        static constexpr Field ssi{"SSI", 12};                    ///< the select SSM puts in the pad's place
        static constexpr Field crc33_17{"CRC33_17", 13};          ///< the polynomial's top bit, past CRCPOLY's
        static constexpr Field rcrcini{"RCRCINI", 14};
        static constexpr Field tcrcini{"TCRCINI", 15};
        static constexpr Field iolock{"IOLOCK", 16, 1, Access::rs, &disabled};
        static constexpr Field fields[]{spe, masrx,    cstart,  csusp,   hddir,
                                        ssi, crc33_17, rcrcini, tcrcini, iolock};
        static constexpr Register reg{"CR1", 0x00, 0x0000'0000, fields};
    };

    /// Control register 2 (58.11.2): the frames of the transaction, 0 for
    /// one without an end.
    struct Cr2 {
        static constexpr Field tsize{"TSIZE", 0, 16, disabled};
        static constexpr Field fields[]{tsize};
        static constexpr Register reg{"CR2", 0x04, 0x0000'0000, fields};
    };

    /// Configuration register 1 (58.11.3).
    struct Cfg1 {
        static constexpr Field dsize{"DSIZE", 0, 5, disabled};    ///< the frame's bits less one, 3 at least
        static constexpr Field fthlv{"FTHLV", 5, 4, disabled};    ///< the packet's frames less one
        static constexpr Field udrcfg{"UDRCFG", 9, 1, disabled};  ///< under-run: 0 = UDRDR, 1 = the last frame received
        static constexpr Field rxdmaen{"RXDMAEN", 14, 1, disabled};
        static constexpr Field txdmaen{"TXDMAEN", 15, 1, disabled};
        static constexpr Field crcsize{"CRCSIZE", 16, 5, disabled};
        static constexpr Field crcen{"CRCEN", 22, 1, disabled};
        static constexpr Field drds{"DRDS", 24, 1, disabled};     ///< not on every part (58.3, table 645)
        static constexpr Field mbr{"MBR", 28, 3, disabled};       ///< SCK = the kernel clock / 2^(MBR + 1)
        static constexpr Field bpass{"BPASS", 31, 1, disabled};   ///< SCK = the kernel clock
        static constexpr Field fields[]{dsize,   fthlv, udrcfg, rxdmaen, txdmaen,
                                        crcsize, crcen, drds,   mbr,     bpass};
        static constexpr Register reg{"CFG1", 0x08, 0x0007'0007, fields};
    };

    /// Configuration register 2 (58.11.4).
    struct Cfg2 {
        static constexpr Field mssi{"MSSI", 0, 4, disabled};      ///< SCK periods from the select to the first frame
        static constexpr Field midi{"MIDI", 4, 4, disabled};      ///< SCK periods between two frames
        static constexpr Field rdiom{"RDIOM", 13, 1, disabled};   ///< RDY: 0 = always active inside, 1 = the pad
        static constexpr Field rdiop{"RDIOP", 14, 1, disabled};   ///< RDY active: 0 = high, 1 = low
        static constexpr Field ioswp{"IOSWP", 15, 1, disabled};
        static constexpr Field comm{"COMM", 17, 2, disabled};
        static constexpr Field sp{"SP", 19, 3, disabled};         ///< 0 = Motorola, 1 = TI
        static constexpr Field master{"MASTER", 22, 1, disabled};
        static constexpr Field lsbfrst{"LSBFRST", 23, 1, disabled};
        static constexpr Field cpha{"CPHA", 24, 1, disabled};
        static constexpr Field cpol{"CPOL", 25, 1, disabled};
        static constexpr Field ssm{"SSM", 26, 1, disabled};
        static constexpr Field ssiop{"SSIOP", 28, 1, disabled};   ///< the select's active level
        static constexpr Field ssoe{"SSOE", 29, 1, disabled};
        static constexpr Field ssom{"SSOM", 30, 1, disabled};
        static constexpr Field afcntr{"AFCNTR", 31, 1, disabled}; ///< the pads stay driven while SPE is down
        static constexpr Field fields[]{mssi,    midi, rdiom, rdiop, ioswp, comm, sp,   master,
                                        lsbfrst, cpha, cpol,  ssm,   ssiop, ssoe, ssom, afcntr};
        static constexpr Register reg{"CFG2", 0x0C, 0x0000'0000, fields};
    };

    /// Interrupt enable register (58.11.5). The event TXTF clears TXPIE
    /// and DXPIE.
    struct Ier {
        static constexpr Field rxpie{"RXPIE", 0};
        static constexpr Field txpie{"TXPIE", 1};
        static constexpr Field dxpie{"DXPIE", 2};
        static constexpr Field eotie{"EOTIE", 3};                 ///< EOT, SUSP and TXC
        static constexpr Field txtfie{"TXTFIE", 4};
        static constexpr Field udrie{"UDRIE", 5};
        static constexpr Field ovrie{"OVRIE", 6};
        static constexpr Field crceie{"CRCEIE", 7};
        static constexpr Field tifreie{"TIFREIE", 8};
        static constexpr Field modfie{"MODFIE", 9};
        static constexpr Field fields[]{rxpie, txpie, dxpie, eotie, txtfie, udrie, ovrie, crceie, tifreie, modfie};
        static constexpr Register reg{"IER", 0x10, 0x0000'0000, fields};
    };

    /// Status register (58.11.6). EOT, TXTF and the errors are cleared
    /// through IFCR; RXP, TXP, DXP and the levels follow the FIFOs.
    struct Sr {
        static constexpr Field rxp{"RXP", 0, 1, Access::r};
        static constexpr Field txp{"TXP", 1, 1, Access::r};
        static constexpr Field dxp{"DXP", 2, 1, Access::r};
        static constexpr Field eot{"EOT", 3, 1, Access::r};
        static constexpr Field txtf{"TXTF", 4, 1, Access::r};
        static constexpr Field udr{"UDR", 5, 1, Access::r};
        static constexpr Field ovr{"OVR", 6, 1, Access::r};
        static constexpr Field crce{"CRCE", 7, 1, Access::r};
        static constexpr Field tifre{"TIFRE", 8, 1, Access::r};
        static constexpr Field modf{"MODF", 9, 1, Access::r};
        static constexpr Field susp{"SUSP", 11, 1, Access::r};
        static constexpr Field txc{"TXC", 12, 1, Access::r};
        static constexpr Field rxplvl{"RXPLVL", 13, 2, Access::r};   ///< frames past the last whole word
        static constexpr Field rxwne{"RXWNE", 15, 1, Access::r};     ///< four bytes at least are there
        static constexpr Field ctsize{"CTSIZE", 16, 16, Access::r};  ///< frames left, "not quite reliable" on traffic
        static constexpr Field fields[]{rxp, txp,   dxp,  eot,  txtf, udr,    ovr,   crce,
                                        tifre, modf, susp, txc, rxplvl, rxwne, ctsize};
        static constexpr Register reg{"SR", 0x14, 0x0000'1002, fields};
    };

    /// Flag clear register (58.11.7): a one clears, a zero does nothing.
    struct Ifcr {
        static constexpr Field eotc{"EOTC", 3, 1, Access::w};
        static constexpr Field txtfc{"TXTFC", 4, 1, Access::w};
        static constexpr Field udrc{"UDRC", 5, 1, Access::w};
        static constexpr Field ovrc{"OVRC", 6, 1, Access::w};
        static constexpr Field crcec{"CRCEC", 7, 1, Access::w};
        static constexpr Field tifrec{"TIFREC", 8, 1, Access::w};
        static constexpr Field modfc{"MODFC", 9, 1, Access::w};
        static constexpr Field suspc{"SUSPC", 11, 1, Access::w};
        static constexpr Field fields[]{eotc, txtfc, udrc, ovrc, crcec, tifrec, modfc, suspc};
        static constexpr Register reg{"IFCR", 0x18, 0x0000'0000, fields};
    };

    /// The way into the transmit FIFO and out of the receive one (58.11.8,
    /// 58.11.9): the width of the access is how much it moves, never less
    /// than a frame.
    struct Txdr {
        static constexpr Field txdr{"TXDR", 0, 32, Access::port};
        static constexpr Field fields[]{txdr};
        static constexpr Register reg{"TXDR", 0x20, 0x0000'0000, fields};
    };
    struct Rxdr {
        static constexpr Field rxdr{"RXDR", 0, 32, Access::port};
        static constexpr Field fields[]{rxdr};
        static constexpr Register reg{"RXDR", 0x30, 0x0000'0000, fields};
    };

    /// CRC polynomial register (58.11.10): its highest set bit is the
    /// polynomial's length, which exceeds the frame's.
    struct Crcpoly {
        static constexpr Field crcpoly{"CRCPOLY", 0, 32, disabled};
        static constexpr Field fields[]{crcpoly};
        static constexpr Register reg{"CRCPOLY", 0x40, 0x0000'0107, fields};
    };

    /// The two checksums as the block computes them (58.11.11, 58.11.12).
    struct Txcrc {
        static constexpr Field txcrc{"TXCRC", 0, 32, Access::r};
        static constexpr Field fields[]{txcrc};
        static constexpr Register reg{"TXCRC", 0x44, 0x0000'0000, fields};
    };
    struct Rxcrc {
        static constexpr Field rxcrc{"RXCRC", 0, 32, Access::r};
        static constexpr Field fields[]{rxcrc};
        static constexpr Register reg{"RXCRC", 0x48, 0x0000'0000, fields};
    };

    /// What a client sends with an empty transmit FIFO (58.11.13).
    struct Udrdr {
        static constexpr Field udrdr{"UDRDR", 0, 32, disabled};
        static constexpr Field fields[]{udrdr};
        static constexpr Register reg{"UDRDR", 0x4C, 0x0000'0000, fields};
    };

    /// I2S configuration register (58.11.14), reserved in an instance
    /// without I2S.
    struct I2scfgr {
        static constexpr Field i2smod{"I2SMOD", 0, 1, disabled};
        static constexpr Field i2scfg{"I2SCFG", 1, 3, disabled};
        static constexpr Field i2sstd{"I2SSTD", 4, 2, disabled};
        static constexpr Field pcmsync{"PCMSYNC", 7, 1, disabled};
        static constexpr Field datlen{"DATLEN", 8, 2, disabled};
        static constexpr Field chlen{"CHLEN", 10, 1, disabled};
        static constexpr Field ckpol{"CKPOL", 11, 1, disabled};
        static constexpr Field fixch{"FIXCH", 12, 1, disabled};
        static constexpr Field wsinv{"WSINV", 13, 1, disabled};
        static constexpr Field datfmt{"DATFMT", 14, 1, disabled};
        static constexpr Field i2sdiv{"I2SDIV", 16, 8, disabled};
        static constexpr Field odd{"ODD", 24, 1, disabled};
        static constexpr Field mckoe{"MCKOE", 25, 1, disabled};
        static constexpr Field fields[]{i2smod, i2scfg, i2sstd, pcmsync, datlen, chlen, ckpol,
                                        fixch,  wsinv,  datfmt, i2sdiv,  odd,    mckoe};
        static constexpr Register reg{"I2SCFGR", 0x50, 0x0000'0000, fields};
    };

    static constexpr Register registers[]{Cr1::reg,  Cr2::reg,     Cfg1::reg,  Cfg2::reg,  Ier::reg,
                                          Sr::reg,   Ifcr::reg,    Txdr::reg,  Rxdr::reg,  Crcpoly::reg,
                                          Txcrc::reg, Rxcrc::reg,  Udrdr::reg, I2scfgr::reg};
    static constexpr RegisterBlock block{"spi_v5", 0x54, registers};

    /// The block's map: `Word` is a memory-mapped register on a chip and a
    /// model's word on the host.
    template <typename Word>
    struct Block {
        Word CR1;
        Word CR2;
        Word CFG1;
        Word CFG2;
        Word IER;
        Word SR;
        Word IFCR;
        Word reserved_1c;
        Word TXDR;
        Word reserved_24[3];
        Word RXDR;
        Word reserved_34[3];
        Word CRCPOLY;
        Word TXCRC;
        Word RXCRC;
        Word UDRDR;
        Word I2SCFGR;
    };
};

static_assert(well_formed(SpiV5Regs::block));
static_assert(SpiV5Regs::disabled.mask == SpiV5Regs::Cr1::spe);
static_assert(offsetof(SpiV5Regs::Block<MmioWord>, SR) == SpiV5Regs::Sr::reg.offset &&
              offsetof(SpiV5Regs::Block<MmioWord>, TXDR) == SpiV5Regs::Txdr::reg.offset &&
              offsetof(SpiV5Regs::Block<MmioWord>, RXDR) == SpiV5Regs::Rxdr::reg.offset &&
              offsetof(SpiV5Regs::Block<MmioWord>, CRCPOLY) == SpiV5Regs::Crcpoly::reg.offset &&
              offsetof(SpiV5Regs::Block<MmioWord>, I2SCFGR) == SpiV5Regs::I2scfgr::reg.offset &&
              sizeof(SpiV5Regs::Block<MmioWord>) == SpiV5Regs::block.size,
              "the map and the description put a register at one offset");

} // namespace brio
