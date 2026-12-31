/*
 * i2c_v2.hpp
 *
 * The registers of ST's I2C block, version 2: the one with a byte counter,
 * a timing register and automatic end mode. The STM32G0 and the STM32G4
 * carry it on every instance, the STM32F410, F412, F413 and F446 on the
 * one instance they call FMPI2C. This file is the description the driver
 * (brio/st/i2c_v2.hpp), the host's model (brio/host/sim_i2c_v2.hpp) and
 * the bench suite are written against, in the words of util/register.hpp.
 *
 * The source is the manual, read in three copies: RM0444 Rev 6 section
 * 32.9 (STM32G0), RM0440 Rev 9 section 39.9 (STM32G4) and RM0390 Rev 6
 * section 23.7 (STM32F446). Section numbers below are RM0444's. They
 * describe the same bits but one: RM0390 leaves CR1's bit 18, WUPEN,
 * reserved, because the FMPI2C does not wake its chip.
 *
 * On an instance without SMBus support (RM0444 32.3) PECEN, ALERTEN,
 * SMBDEN, SMBHEN, PECBYTE, the ALERT, TIMEOUT and PECERR flags with their
 * clear bits, TIMEOUTR and PECR are "reserved and forced by hardware to
 * 0"; on one without wake-up WUPEN is. The registers are "accessed by
 * words (32-bit)" (32.9).
 *
 * The locks are the manual's notes: "only when the I2C peripheral is
 * disabled" (`disabled`), "changing these bits when the START bit is set
 * is not allowed" (`starting`), and an address or a time-out written only
 * while its own enable is clear.
 */

#pragma once

#include <stddef.h>

#include "util/register.hpp"

namespace brio {

struct I2cV2Regs {
    static constexpr Lock disabled{"PE", 0x00, 1u << 0};
    static constexpr Lock starting{"START", 0x04, 1u << 13};
    static constexpr Lock oa1_off{"OA1EN", 0x08, 1u << 15};
    static constexpr Lock oa2_off{"OA2EN", 0x0C, 1u << 15};
    static constexpr Lock timeout_a_off{"TIMOUTEN", 0x14, 1u << 15};
    static constexpr Lock timeout_b_off{"TEXTEN", 0x14, 1u << 31};

    /// Control register 1 (32.9.1).
    struct Cr1 {
        static constexpr Field pe{"PE", 0};                       ///< clear, it resets the state machines and the flags
        static constexpr Field txie{"TXIE", 1};
        static constexpr Field rxie{"RXIE", 2};
        static constexpr Field addrie{"ADDRIE", 3};
        static constexpr Field nackie{"NACKIE", 4};
        static constexpr Field stopie{"STOPIE", 5};
        static constexpr Field tcie{"TCIE", 6};                   ///< TC and TCR
        static constexpr Field errie{"ERRIE", 7};                 ///< the six error flags
        static constexpr Field dnf{"DNF", 8, 4, disabled};        ///< the digital filter, in kernel clocks
        static constexpr Field anfoff{"ANFOFF", 12, 1, disabled};
        static constexpr Field txdmaen{"TXDMAEN", 14};
        static constexpr Field rxdmaen{"RXDMAEN", 15};
        static constexpr Field sbc{"SBC", 16};                    ///< a client counts its bytes too
        static constexpr Field nostretch{"NOSTRETCH", 17, 1, disabled};
        static constexpr Field wupen{"WUPEN", 18};                ///< only with DNF = 0
        static constexpr Field gcen{"GCEN", 19};
        static constexpr Field smbhen{"SMBHEN", 20};
        static constexpr Field smbden{"SMBDEN", 21};
        static constexpr Field alerten{"ALERTEN", 22};
        static constexpr Field pecen{"PECEN", 23};
        static constexpr Field fields[]{pe,      txie,    rxie, addrie,    nackie, stopie, tcie,   errie,  dnf,     anfoff,
                                        txdmaen, rxdmaen, sbc,  nostretch, wupen,  gcen,   smbhen, smbden, alerten, pecen};
        static constexpr Register reg{"CR1", 0x00, 0x00000000, fields};
    };

    /// Control register 2 (32.9.2). A 0 written to an `rs` bit does nothing.
    struct Cr2 {
        static constexpr Field sadd{"SADD", 0, 10, starting};     ///< a 7-bit address sits in bits 7:1
        static constexpr Field rd_wrn{"RD_WRN", 10, 1, starting};
        static constexpr Field add10{"ADD10", 11, 1, starting};
        static constexpr Field head10r{"HEAD10R", 12, 1, starting};
        static constexpr Field start{"START", 13, 1, Access::rs};
        static constexpr Field stop{"STOP", 14, 1, Access::rs};
        static constexpr Field nack{"NACK", 15, 1, Access::rs};
        static constexpr Field nbytes{"NBYTES", 16, 8, starting};
        static constexpr Field reload{"RELOAD", 24};
        static constexpr Field autoend{"AUTOEND", 25};
        static constexpr Field pecbyte{"PECBYTE", 26, 1, Access::rs};
        static constexpr Field fields[]{sadd, rd_wrn, add10,  head10r, start,  stop,
                                        nack, nbytes, reload, autoend, pecbyte};
        static constexpr Register reg{"CR2", 0x04, 0x00000000, fields};
    };

    /// Own address 1 register (32.9.3).
    struct Oar1 {
        static constexpr Field oa1{"OA1", 0, 10, oa1_off};        ///< a 7-bit address sits in bits 7:1
        static constexpr Field oa1mode{"OA1MODE", 10, 1, oa1_off};
        static constexpr Field oa1en{"OA1EN", 15};
        static constexpr Field fields[]{oa1, oa1mode, oa1en};
        static constexpr Register reg{"OAR1", 0x08, 0x00000000, fields};
    };

    /// Own address 2 register (32.9.4): 7-bit addresses alone, and a mask.
    struct Oar2 {
        static constexpr Field oa2{"OA2", 1, 7, oa2_off};
        static constexpr Field oa2msk{"OA2MSK", 8, 3, oa2_off};   ///< the low bits not compared; 7 = none is
        static constexpr Field oa2en{"OA2EN", 15};
        static constexpr Field fields[]{oa2, oa2msk, oa2en};
        static constexpr Register reg{"OAR2", 0x0C, 0x00000000, fields};
    };

    /// Timing register (32.9.5), "configured when the I2C peripheral is
    /// disabled".
    struct Timingr {
        static constexpr Field scll{"SCLL", 0, 8, disabled};      ///< SCLL + 1 prescaled clocks
        static constexpr Field sclh{"SCLH", 8, 8, disabled};      ///< SCLH + 1
        static constexpr Field sdadel{"SDADEL", 16, 4, disabled}; ///< SDADEL
        static constexpr Field scldel{"SCLDEL", 20, 4, disabled}; ///< SCLDEL + 1
        static constexpr Field presc{"PRESC", 28, 4, disabled};   ///< the prescaled clock is PRESC + 1 kernel clocks
        static constexpr Field fields[]{scll, sclh, sdadel, scldel, presc};
        static constexpr Register reg{"TIMINGR", 0x10, 0x00000000, fields};
    };

    /// Time-out register (32.9.6), in units of 2048 kernel clocks, and of 4
    /// for TIMEOUTA with TIDLE.
    struct Timeoutr {
        static constexpr Field timeouta{"TIMEOUTA", 0, 12, timeout_a_off};
        static constexpr Field tidle{"TIDLE", 12, 1, timeout_a_off};
        static constexpr Field timouten{"TIMOUTEN", 15};
        static constexpr Field timeoutb{"TIMEOUTB", 16, 12, timeout_b_off};
        static constexpr Field texten{"TEXTEN", 31};
        static constexpr Field fields[]{timeouta, tidle, timouten, timeoutb, texten};
        static constexpr Register reg{"TIMEOUTR", 0x14, 0x00000000, fields};
    };

    /// Interrupt and status register (32.9.7). TXE and TXIS can be set by
    /// software, the first to flush the transmit register, the second with
    /// NOSTRETCH alone.
    struct Isr {
        static constexpr Field txe{"TXE", 0, 1, Access::rs};
        static constexpr Field txis{"TXIS", 1, 1, Access::rs};
        static constexpr Field rxne{"RXNE", 2, 1, Access::r};
        static constexpr Field addr{"ADDR", 3, 1, Access::r};
        static constexpr Field nackf{"NACKF", 4, 1, Access::r};
        static constexpr Field stopf{"STOPF", 5, 1, Access::r};
        static constexpr Field tc{"TC", 6, 1, Access::r};
        static constexpr Field tcr{"TCR", 7, 1, Access::r};
        static constexpr Field berr{"BERR", 8, 1, Access::r};
        static constexpr Field arlo{"ARLO", 9, 1, Access::r};
        static constexpr Field ovr{"OVR", 10, 1, Access::r};
        static constexpr Field pecerr{"PECERR", 11, 1, Access::r};
        static constexpr Field timeout{"TIMEOUT", 12, 1, Access::r};
        static constexpr Field alert{"ALERT", 13, 1, Access::r};
        static constexpr Field busy{"BUSY", 15, 1, Access::r};
        static constexpr Field dir{"DIR", 16, 1, Access::r};      ///< 1 = the host reads
        static constexpr Field addcode{"ADDCODE", 17, 7, Access::r};
        static constexpr Field fields[]{txe,  txis, rxne,   addr,    nackf, stopf, tc,  tcr,    berr,
                                        arlo, ovr,  pecerr, timeout, alert, busy,  dir, addcode};
        static constexpr Register reg{"ISR", 0x18, 0x00000001, fields};
    };

    /// Interrupt clear register (32.9.8). ADDRCF clears CR2's START too.
    struct Icr {
        static constexpr Field addrcf{"ADDRCF", 3, 1, Access::w};
        static constexpr Field nackcf{"NACKCF", 4, 1, Access::w};
        static constexpr Field stopcf{"STOPCF", 5, 1, Access::w};
        static constexpr Field berrcf{"BERRCF", 8, 1, Access::w};
        static constexpr Field arlocf{"ARLOCF", 9, 1, Access::w};
        static constexpr Field ovrcf{"OVRCF", 10, 1, Access::w};
        static constexpr Field peccf{"PECCF", 11, 1, Access::w};
        static constexpr Field timoutcf{"TIMOUTCF", 12, 1, Access::w};
        static constexpr Field alertcf{"ALERTCF", 13, 1, Access::w};
        static constexpr Field fields[]{addrcf, nackcf, stopcf, berrcf, arlocf, ovrcf, peccf, timoutcf, alertcf};
        static constexpr Register reg{"ICR", 0x1C, 0x00000000, fields};
    };

    /// The checksum as the block computes it (32.9.9).
    struct Pecr {
        static constexpr Field pec{"PEC", 0, 8, Access::r};
        static constexpr Field fields[]{pec};
        static constexpr Register reg{"PECR", 0x20, 0x00000000, fields};
    };

    /// Receive data register (32.9.10): reading it clears RXNE.
    struct Rxdr {
        static constexpr Field rxdata{"RXDATA", 0, 8, Access::r};
        static constexpr Field fields[]{rxdata};
        static constexpr Register reg{"RXDR", 0x24, 0x00000000, fields};
    };

    /// Transmit data register (32.9.11), "written only when TXE = 1".
    struct Txdr {
        static constexpr Field txdata{"TXDATA", 0, 8};
        static constexpr Field fields[]{txdata};
        static constexpr Register reg{"TXDR", 0x28, 0x00000000, fields};
    };

    static constexpr Register registers[]{Cr1::reg,      Cr2::reg, Oar1::reg, Oar2::reg, Timingr::reg, Timeoutr::reg,
                                          Isr::reg,      Icr::reg, Pecr::reg, Rxdr::reg, Txdr::reg};
    static constexpr RegisterBlock block{"i2c_v2", 0x2C, registers};

    /// The block's map: `Word` is a memory-mapped register on a chip and a
    /// model's word on the host.
    template <typename Word>
    struct Block {
        Word CR1;
        Word CR2;
        Word OAR1;
        Word OAR2;
        Word TIMINGR;
        Word TIMEOUTR;
        Word ISR;
        Word ICR;
        Word PECR;
        Word RXDR;
        Word TXDR;
    };
};

static_assert(well_formed(I2cV2Regs::block));
static_assert(I2cV2Regs::disabled.mask == I2cV2Regs::Cr1::pe && I2cV2Regs::starting.mask == I2cV2Regs::Cr2::start &&
              I2cV2Regs::oa1_off.mask == I2cV2Regs::Oar1::oa1en && I2cV2Regs::oa2_off.mask == I2cV2Regs::Oar2::oa2en &&
              I2cV2Regs::timeout_a_off.mask == I2cV2Regs::Timeoutr::timouten &&
              I2cV2Regs::timeout_b_off.mask == I2cV2Regs::Timeoutr::texten);
static_assert(offsetof(I2cV2Regs::Block<MmioWord>, TIMINGR) == I2cV2Regs::Timingr::reg.offset &&
              offsetof(I2cV2Regs::Block<MmioWord>, ISR) == I2cV2Regs::Isr::reg.offset &&
              offsetof(I2cV2Regs::Block<MmioWord>, TXDR) == I2cV2Regs::Txdr::reg.offset &&
              sizeof(I2cV2Regs::Block<MmioWord>) == I2cV2Regs::block.size,
              "the map and the description put a register at one offset");

} // namespace brio
