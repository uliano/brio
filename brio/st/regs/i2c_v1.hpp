/*
 * i2c_v1.hpp
 *
 * The registers of ST's I2C block, version 1: the one whose transfers
 * advance by sequences of software, a status register read and another
 * register written, with one byte of buffer and no byte counter. The
 * STM32F4 carries it as I2C1 to I2C3. This file is the description the
 * driver (brio/st/i2c_v1.hpp), the host's model (brio/host/sim_i2c_v1.hpp)
 * and the bench suite are written against, in the words of
 * util/register.hpp.
 *
 * The source is the manual, RM0090 Rev 22 section 27.6 (STM32F405 to
 * STM32F439); section numbers below are that manual's. RM0390 Rev 6
 * section 24.6 (STM32F446), RM0383 section 18.6 (STM32F411) and RM0386
 * section 29.6 (STM32F469) describe the same registers and bits.
 *
 * One register is not on every chip that carries the block: FLTR, the noise
 * filters, which "is available on STM32F42xxx and STM32F43xxx only"
 * (27.6.10) and is in RM0390, RM0383 and RM0386 too. A chip's table says
 * whether it is there.
 *
 * The registers are 16 bits wide, "accessed by half-words (16 bits) or words
 * (32 bits)" (27.6); the driver uses words. The locks are the manual's
 * notes: CCR, TRISE and FLTR "must be configured only when the I2C is
 * disabled (PE = 0)" (27.6.8 to 27.6.10).
 */

#pragma once

#include <stddef.h>

#include "util/register.hpp"

namespace brio {

struct I2cV1Regs {
    static constexpr Lock disabled{"PE", 0x00, 1u << 0};

    /// Control register 1 (27.6.1). While START, STOP or PEC is set, software
    /// "must not perform any write access" to the register: the hardware
    /// clears each when it has done what it asks.
    struct Cr1 {
        static constexpr Field pe{"PE", 0};
        static constexpr Field smbus{"SMBUS", 1};
        static constexpr Field smbtype{"SMBTYPE", 3};             ///< 1 = the SMBus host
        static constexpr Field enarp{"ENARP", 4};
        static constexpr Field enpec{"ENPEC", 5};
        static constexpr Field engc{"ENGC", 6};
        static constexpr Field nostretch{"NOSTRETCH", 7};         ///< a target's alone
        static constexpr Field start{"START", 8};
        static constexpr Field stop{"STOP", 9};
        static constexpr Field ack{"ACK", 10};                    ///< cleared by PE = 0
        static constexpr Field pos{"POS", 11};                    ///< ACK and PEC speak of the next byte; cleared by PE = 0
        static constexpr Field pec{"PEC", 12};
        static constexpr Field alert{"ALERT", 13};                ///< cleared by PE = 0
        static constexpr Field swrst{"SWRST", 15};
        static constexpr Field fields[]{pe,    smbus, smbtype, enarp, enpec, engc,  nostretch,
                                        start, stop,  ack,     pos,   pec,   alert, swrst};
        static constexpr Register reg{"CR1", 0x00, 0x00000000, fields};
    };

    /// Control register 2 (27.6.2).
    struct Cr2 {
        static constexpr Field freq{"FREQ", 0, 6};                ///< the bus clock in MHz, 2 to 50
        static constexpr Field iterren{"ITERREN", 8};             ///< the seven error flags
        static constexpr Field itevten{"ITEVTEN", 9};             ///< SB, ADDR, ADD10, STOPF, BTF
        static constexpr Field itbufen{"ITBUFEN", 10};            ///< with ITEVTEN, TXE and RXNE too
        static constexpr Field dmaen{"DMAEN", 11};
        static constexpr Field last{"LAST", 12};                  ///< the DMA's next end is the last
        static constexpr Field fields[]{freq, iterren, itevten, itbufen, dmaen, last};
        static constexpr Register reg{"CR2", 0x04, 0x00000000, fields};
    };

    /// Own address register 1 (27.6.3). Bit 14 has no name and "should always
    /// be kept at 1 by software", though it resets to 0.
    struct Oar1 {
        static constexpr Field add{"ADD", 0, 10};                 ///< a 7-bit address sits in bits 7:1
        static constexpr Field bit14{"BIT14", 14};
        static constexpr Field addmode{"ADDMODE", 15};            ///< 1 = a 10-bit address
        static constexpr Field fields[]{add, bit14, addmode};
        static constexpr Register reg{"OAR1", 0x08, 0x00000000, fields};
    };

    /// Own address register 2 (27.6.4): 7-bit addressing alone.
    struct Oar2 {
        static constexpr Field endual{"ENDUAL", 0};
        static constexpr Field add2{"ADD2", 1, 7};
        static constexpr Field fields[]{endual, add2};
        static constexpr Register reg{"OAR2", 0x0C, 0x00000000, fields};
    };

    /// Data register (27.6.5): the byte received, or the one to transmit.
    struct Dr {
        static constexpr Field dr{"DR", 0, 8, Access::port};
        static constexpr Field fields[]{dr};
        static constexpr Register reg{"DR", 0x10, 0x00000000, fields};
    };

    /// Status register 1 (27.6.6). The events, bits 0 to 7, fall by the
    /// sequences of 27.3; the errors by writing 0.
    struct Sr1 {
        static constexpr Field sb{"SB", 0, 1, Access::r};         ///< falls by reading SR1, then writing DR
        static constexpr Field addr{"ADDR", 1, 1, Access::r};     ///< by reading SR1, then SR2
        static constexpr Field btf{"BTF", 2, 1, Access::r};       ///< by an access to DR, or a START or STOP
        static constexpr Field add10{"ADD10", 3, 1, Access::r};   ///< by reading SR1, then writing DR
        static constexpr Field stopf{"STOPF", 4, 1, Access::r};   ///< by reading SR1, then writing CR1
        static constexpr Field rxne{"RXNE", 6, 1, Access::r};
        static constexpr Field txe{"TXE", 7, 1, Access::r};
        static constexpr Field berr{"BERR", 8, 1, Access::rc_w0};
        static constexpr Field arlo{"ARLO", 9, 1, Access::rc_w0};
        static constexpr Field af{"AF", 10, 1, Access::rc_w0};
        static constexpr Field ovr{"OVR", 11, 1, Access::rc_w0};
        static constexpr Field pecerr{"PECERR", 12, 1, Access::rc_w0};
        static constexpr Field timeout{"TIMEOUT", 14, 1, Access::rc_w0};
        static constexpr Field smbalert{"SMBALERT", 15, 1, Access::rc_w0};
        static constexpr Field fields[]{sb,   addr, btf, add10, stopf,  rxne,    txe,
                                        berr, arlo, af,  ovr,   pecerr, timeout, smbalert};
        static constexpr Register reg{"SR1", 0x14, 0x00000000, fields};
    };

    /// Status register 2 (27.6.7). Reading it after SR1 clears ADDR, "even if
    /// the ADDR flag was set after reading" SR1.
    struct Sr2 {
        static constexpr Field msl{"MSL", 0, 1, Access::r};       ///< 1 = controller mode
        static constexpr Field busy{"BUSY", 1, 1, Access::r};
        static constexpr Field tra{"TRA", 2, 1, Access::r};       ///< 1 = data bytes go out
        static constexpr Field gencall{"GENCALL", 4, 1, Access::r};
        static constexpr Field smbdefault{"SMBDEFAULT", 5, 1, Access::r};
        static constexpr Field smbhost{"SMBHOST", 6, 1, Access::r};
        static constexpr Field dualf{"DUALF", 7, 1, Access::r};   ///< OAR2 matched
        static constexpr Field pec{"PEC", 8, 8, Access::r};
        static constexpr Field fields[]{msl, busy, tra, gencall, smbdefault, smbhost, dualf, pec};
        static constexpr Register reg{"SR2", 0x18, 0x00000000, fields};
    };

    /// Clock control register (27.6.8), a controller's alone.
    struct Ccr {
        static constexpr Field ccr{"CCR", 0, 12, disabled};       ///< in periods of the bus clock
        static constexpr Field duty{"DUTY", 14, 1, disabled};     ///< fast mode: low to high 2, or 16 to 9
        static constexpr Field fs{"FS", 15, 1, disabled};         ///< fast mode
        static constexpr Field fields[]{ccr, duty, fs};
        static constexpr Register reg{"CCR", 0x1C, 0x00000000, fields};
    };

    /// Rise time register (27.6.9): the longest rise of SCL in periods of the
    /// bus clock, plus one.
    struct Trise {
        static constexpr Field trise{"TRISE", 0, 6, disabled};
        static constexpr Field fields[]{trise};
        static constexpr Register reg{"TRISE", 0x20, 0x00000002, fields};
    };

    /// Noise filter register (27.6.10), where the chip has it.
    struct Fltr {
        static constexpr Field dnf{"DNF", 0, 4, disabled};        ///< the digital filter, in periods of the bus clock
        static constexpr Field anoff{"ANOFF", 4, 1, disabled};    ///< 1 = the analog filter off
        static constexpr Field fields[]{dnf, anoff};
        static constexpr Register reg{"FLTR", 0x24, 0x00000000, fields};
    };

    static constexpr Register registers[]{Cr1::reg, Cr2::reg, Oar1::reg, Oar2::reg,  Dr::reg,
                                          Sr1::reg, Sr2::reg, Ccr::reg,  Trise::reg, Fltr::reg};
    static constexpr RegisterBlock block{"i2c_v1", 0x28, registers};

    /// The block's map: `Word` is a memory-mapped register on a chip and a
    /// model's word on the host.
    template <typename Word>
    struct Block {
        Word CR1;
        Word CR2;
        Word OAR1;
        Word OAR2;
        Word DR;
        Word SR1;
        Word SR2;
        Word CCR;
        Word TRISE;
        Word FLTR;
    };
};

static_assert(well_formed(I2cV1Regs::block));
static_assert(I2cV1Regs::disabled.mask == I2cV1Regs::Cr1::pe);
static_assert(offsetof(I2cV1Regs::Block<MmioWord>, DR) == I2cV1Regs::Dr::reg.offset &&
              offsetof(I2cV1Regs::Block<MmioWord>, SR2) == I2cV1Regs::Sr2::reg.offset &&
              offsetof(I2cV1Regs::Block<MmioWord>, FLTR) == I2cV1Regs::Fltr::reg.offset &&
              sizeof(I2cV1Regs::Block<MmioWord>) == I2cV1Regs::block.size,
              "the map and the description put a register at one offset");

} // namespace brio
