/*
 * spi_v3.hpp
 *
 * The registers of ST's SPI/I2S block, version 3: the one with 4- to
 * 16-bit frames, a 32-bit FIFO each way, the data packing and the NSS
 * pulse. The STM32G0 and the STM32G4 carry it. This file is the
 * description the driver (brio/st/spi_v3.hpp), the host's model
 * (brio/host/sim_spi_v3.hpp) and the bench suite are written against, in
 * the words of util/register.hpp.
 *
 * The source is the manual, read in two copies that agree word for word:
 * RM0444 Rev 6 section 35.9 (STM32G0) and RM0440 Rev 9 section 42.9
 * (STM32G4). Section numbers below are RM0444's; RM0440's 42.9.n is
 * 35.9.n. The device headers and the SVD files of both families were
 * compared with it field by field (test/st_registers says how, and lists
 * where one of them disagrees and which source is right).
 *
 * The locks are the manual's notes, field by field, in its two strengths:
 * "should/must be written only when the SPI is disabled" (`disabled`) and
 * "should not be changed when communication is ongoing" (`idle`); the I2S
 * fields "should be configured when the I2S is disabled" (`i2s_off`). SSI,
 * SSM, SSOE, BIDIOE, BIDIMODE, RXONLY, DS and FRXTH carry no such note.
 */

#pragma once

#include <stddef.h>

#include "util/register.hpp"

namespace brio {

struct SpiV3Regs {
    static constexpr Lock disabled{"SPE", 0x00, 1u << 6};
    static constexpr Lock idle{"BSY", 0x08, 1u << 7};
    static constexpr Lock i2s_off{"I2SE", 0x1C, 1u << 10};

    /// Control register 1 (35.9.1). Not used in I2S mode.
    struct Cr1 {
        static constexpr Field cpha{"CPHA", 0, 1, idle};
        static constexpr Field cpol{"CPOL", 1, 1, idle};
        static constexpr Field mstr{"MSTR", 2, 1, idle};
        static constexpr Field br{"BR", 3, 3, idle};              ///< SCK = PCLK / 2^(BR + 1)
        static constexpr Field spe{"SPE", 6};
        static constexpr Field lsbfirst{"LSBFIRST", 7, 1, idle};
        static constexpr Field ssi{"SSI", 8};                     ///< the select SSM puts in the pad's place
        static constexpr Field ssm{"SSM", 9};
        static constexpr Field rxonly{"RXONLY", 10};
        static constexpr Field crcl{"CRCL", 11, 1, disabled};     ///< 0 = 8 bits, 1 = 16
        static constexpr Field crcnext{"CRCNEXT", 12};
        static constexpr Field crcen{"CRCEN", 13, 1, disabled};
        static constexpr Field bidioe{"BIDIOE", 14};
        static constexpr Field bidimode{"BIDIMODE", 15};
        static constexpr Field fields[]{cpha, cpol, mstr, br,      spe,   lsbfirst, ssi,
                                        ssm,  rxonly, crcl, crcnext, crcen, bidioe, bidimode};
        static constexpr Register reg{"CR1", 0x00, 0x0000, fields};
    };

    /// Control register 2 (35.9.2).
    struct Cr2 {
        static constexpr Field rxdmaen{"RXDMAEN", 0};
        static constexpr Field txdmaen{"TXDMAEN", 1};
        static constexpr Field ssoe{"SSOE", 2};
        static constexpr Field nssp{"NSSP", 3, 1, disabled};
        static constexpr Field frf{"FRF", 4, 1, disabled};        ///< 0 = Motorola, 1 = TI
        static constexpr Field errie{"ERRIE", 5};
        static constexpr Field rxneie{"RXNEIE", 6};
        static constexpr Field txeie{"TXEIE", 7};
        static constexpr Field ds{"DS", 8, 4};                    ///< the frame's bits less one; 0..2 are taken as 7
        static constexpr Field frxth{"FRXTH", 12};                ///< RXNE at 0 = half the FIFO, 1 = a quarter
        static constexpr Field ldma_rx{"LDMA_RX", 13, 1, disabled};
        static constexpr Field ldma_tx{"LDMA_TX", 14, 1, disabled};
        static constexpr Field fields[]{rxdmaen, txdmaen, ssoe, nssp,  frf,     errie,
                                        rxneie,  txeie,   ds,   frxth, ldma_rx, ldma_tx};
        static constexpr Register reg{"CR2", 0x04, 0x0700, fields};
    };

    /// Status register (35.9.3). OVR, MODF, UDR and FRE are cleared by a
    /// sequence of accesses, not by a write to the bit (35.5.11, 35.7.8).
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
        static constexpr Field frlvl{"FRLVL", 9, 2, Access::r};   ///< the receive FIFO: empty, 1/4, 1/2, full
        static constexpr Field ftlvl{"FTLVL", 11, 2, Access::r};  ///< the transmit FIFO: empty, 1/4, 1/2, above
        static constexpr Field fields[]{rxne, txe, chside, udr, crcerr, modf, ovr, bsy, fre, frlvl, ftlvl};
        static constexpr Register reg{"SR", 0x08, 0x0002, fields};
    };

    /// Data register (35.9.4): the way into the transmit FIFO and out of
    /// the receive one, by a byte or a half-word. The width of the access
    /// is how much it moves (35.5.9, "Data packing").
    struct Dr {
        static constexpr Field dr{"DR", 0, 16, Access::port};
        static constexpr Field fields[]{dr};
        static constexpr Register reg{"DR", 0x0C, 0x0000, fields};
    };

    /// CRC polynomial register (35.9.5): "should be odd only".
    struct Crcpr {
        static constexpr Field crcpoly{"CRCPOLY", 0, 16};
        static constexpr Field fields[]{crcpoly};
        static constexpr Register reg{"CRCPR", 0x10, 0x0007, fields};
    };

    /// The two checksums as the block computes them (35.9.6, 35.9.7).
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

    /// I2S configuration register (35.9.8).
    struct I2scfgr {
        static constexpr Field chlen{"CHLEN", 0, 1, i2s_off};     ///< 0 = 16 bits, 1 = 32
        static constexpr Field datlen{"DATLEN", 1, 2, i2s_off};
        static constexpr Field ckpol{"CKPOL", 3, 1, i2s_off};
        static constexpr Field i2sstd{"I2SSTD", 4, 2, i2s_off};
        static constexpr Field pcmsync{"PCMSYNC", 7};
        static constexpr Field i2scfg{"I2SCFG", 8, 2, i2s_off};
        static constexpr Field i2se{"I2SE", 10};
        static constexpr Field i2smod{"I2SMOD", 11, 1, disabled};
        static constexpr Field astrten{"ASTRTEN", 12};
        static constexpr Field fields[]{chlen, datlen, ckpol, i2sstd, pcmsync, i2scfg, i2se, i2smod, astrten};
        static constexpr Register reg{"I2SCFGR", 0x1C, 0x0000, fields};
    };

    /// I2S prescaler register (35.9.9): the divider is 2 x I2SDIV + ODD,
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
    static constexpr RegisterBlock block{"spi_v3", 0x24, registers};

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

static_assert(well_formed(SpiV3Regs::block));
static_assert(SpiV3Regs::disabled.mask == SpiV3Regs::Cr1::spe && SpiV3Regs::idle.mask == SpiV3Regs::Sr::bsy &&
              SpiV3Regs::i2s_off.mask == SpiV3Regs::I2scfgr::i2se);
static_assert(offsetof(SpiV3Regs::Block<MmioWord>, SR) == SpiV3Regs::Sr::reg.offset &&
              offsetof(SpiV3Regs::Block<MmioWord>, DR) == SpiV3Regs::Dr::reg.offset &&
              offsetof(SpiV3Regs::Block<MmioWord>, I2SCFGR) == SpiV3Regs::I2scfgr::reg.offset &&
              sizeof(SpiV3Regs::Block<MmioWord>) == SpiV3Regs::block.size,
              "the map and the description put a register at one offset");

} // namespace brio
