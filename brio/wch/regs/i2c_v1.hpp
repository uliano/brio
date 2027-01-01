/*
 * i2c_v1.hpp (wch/regs)
 *
 * The registers of the I2C block of WCH's CH32V003, CH32V006, CH32X035,
 * CH32V203 and CH32V303: one design, whose transfers advance by sequences of
 * software, a status register read and another register written, with one byte
 * of buffer and no byte counter. This file is the description the driver
 * (brio/wch/i2c_v1.hpp), the host's model (brio/host/sim_wch_i2c_v1.hpp) and
 * the suite are written against, in the words of util/register.hpp.
 *
 * The source is four manuals: CH32FV2x_V3xRM V2.3 section 19.12, whose section
 * numbers are quoted below, CH32X035RM V1.8 section 15.9, CH32V00XRM V1.5
 * section 15.10 and CH32V003RM V1.9 section 13.11. They give every register at
 * the same place, and the fields they share the same bits.
 *
 * NOT EVERY PART HAS EVERY FIELD, and what a part's manual calls reserved
 * software leaves at zero:
 *
 *   RTR                            the CH32V203's and CH32V303's alone;
 *   CTLR1 SMBUS, SMBTYPE, ALERT,
 *   STAR1 TIMEOUT, SMBALERT,
 *   STAR2 SMBDEFAULT, SMBHOST      the same;
 *   CTLR1 ENARP                    those two and the CH32X035.
 *
 * So there are three maps, one a kind of part, and each a RegisterBlock.
 *
 * The registers are 16 bits wide, a word apart. No manual says which width of
 * access they take; the driver uses words.
 *
 * RTR alone carries a lock: "this bit can only be set when PE is cleared"
 * (19.12.9). Of CKCFGR and of CTLR2's FREQ no manual says when they may be
 * written.
 */

#pragma once

#include <stddef.h>

#include "util/register.hpp"

namespace brio {

struct WchI2cV1Regs {
    static constexpr Lock disabled{"PE", 0x00, 1u << 0};

    /// Control register 1 (19.12.1).
    struct Ctlr1 {
        static constexpr Field pe{"PE", 0};
        static constexpr Field smbus{"SMBUS", 1};                 ///< not on every part (the file header)
        static constexpr Field smbtype{"SMBTYPE", 3};             ///< not on every part; 1 = the SMBus host
        static constexpr Field enarp{"ENARP", 4};                 ///< not on every part
        static constexpr Field enpec{"ENPEC", 5};
        static constexpr Field engc{"ENGC", 6};
        static constexpr Field nostretch{"NOSTRETCH", 7};         ///< a target's alone
        static constexpr Field start{"START", 8};                 ///< cleared by the hardware when the START is out
        static constexpr Field stop{"STOP", 9};                   ///< cleared by the hardware when a STOP is seen
        static constexpr Field ack{"ACK", 10};                    ///< cleared by PE = 0
        static constexpr Field pos{"POS", 11};                    ///< ACK and PEC speak of the next byte; cleared by PE = 0
        static constexpr Field pec{"PEC", 12};
        static constexpr Field alert{"ALERT", 13};                ///< not on every part
        static constexpr Field swrst{"SWRST", 15};
        static constexpr Field fields[]{pe,    smbus, smbtype, enarp, enpec, engc,  nostretch,
                                        start, stop,  ack,     pos,   pec,   alert, swrst};
        static constexpr Field arp_fields[]{pe, enarp, enpec, engc, nostretch, start, stop, ack, pos, pec, swrst};
        static constexpr Field small_fields[]{pe, enpec, engc, nostretch, start, stop, ack, pos, pec, swrst};
        static constexpr Register reg{"CTLR1", 0x00, 0x00000000, fields};
        static constexpr Register arp_reg{"CTLR1", 0x00, 0x00000000, arp_fields};
        static constexpr Register small_reg{"CTLR1", 0x00, 0x00000000, small_fields};
    };

    /// Control register 2 (19.12.2).
    struct Ctlr2 {
        static constexpr Field freq{"FREQ", 0, 6};                ///< the bus clock in MHz, in the part's window
        static constexpr Field iterren{"ITERREN", 8};             ///< the error flags
        static constexpr Field itevten{"ITEVTEN", 9};             ///< SB, ADDR, ADD10, STOPF, BTF
        static constexpr Field itbufen{"ITBUFEN", 10};            ///< with ITEVTEN, TXE and RXNE too
        static constexpr Field dmaen{"DMAEN", 11};
        static constexpr Field last{"LAST", 12};                  ///< the DMA's next end is the last
        static constexpr Field fields[]{freq, iterren, itevten, itbufen, dmaen, last};
        static constexpr Register reg{"CTLR2", 0x04, 0x00000000, fields};
    };

    /// Address register 1 (19.12.3). Bits 14:10 are reserved.
    struct Oaddr1 {
        static constexpr Field add{"ADD", 0, 10};                 ///< a 7-bit address sits in bits 7:1
        static constexpr Field addmode{"ADDMODE", 15};            ///< 1 = a 10-bit address
        static constexpr Field fields[]{add, addmode};
        static constexpr Register reg{"OADDR1", 0x08, 0x00000000, fields};
    };

    /// Address register 2 (19.12.4): 7-bit addressing alone.
    struct Oaddr2 {
        static constexpr Field endual{"ENDUAL", 0};
        static constexpr Field add2{"ADD2", 1, 7};
        static constexpr Field fields[]{endual, add2};
        static constexpr Register reg{"OADDR2", 0x0C, 0x00000000, fields};
    };

    /// Data register (19.12.5): the byte received, or the one to transmit.
    struct Datar {
        static constexpr Field dr{"DR", 0, 8, Access::port};
        static constexpr Field fields[]{dr};
        static constexpr Register reg{"DATAR", 0x10, 0x00000000, fields};
    };

    /// Status register 1 (19.12.6). The events, bits 0 to 7, fall by the
    /// sequences of 19.3 and 19.4; the errors by writing 0. The register's text
    /// clears ADD10 by a write of CTLR1 and calls ADDR writable; figures 19-4 and
    /// 19-5 and CH32X035RM 15.9.6 have ADD10 fall by STAR1 read and DATAR
    /// written, and ADDR by STAR1 and STAR2 read, which is what is written here.
    struct Star1 {
        static constexpr Field sb{"SB", 0, 1, Access::r};
        static constexpr Field addr{"ADDR", 1, 1, Access::r};
        static constexpr Field btf{"BTF", 2, 1, Access::r};       ///< by STAR1 read, then DATAR; or a START or STOP
        static constexpr Field add10{"ADD10", 3, 1, Access::r};
        static constexpr Field stopf{"STOPF", 4, 1, Access::r};   ///< by STAR1 read, then CTLR1 written
        static constexpr Field rxne{"RXNE", 6, 1, Access::r};
        static constexpr Field txe{"TXE", 7, 1, Access::r};
        static constexpr Field berr{"BERR", 8, 1, Access::rc_w0};
        static constexpr Field arlo{"ARLO", 9, 1, Access::rc_w0};
        static constexpr Field af{"AF", 10, 1, Access::rc_w0};
        static constexpr Field ovr{"OVR", 11, 1, Access::rc_w0};
        static constexpr Field pecerr{"PECERR", 12, 1, Access::rc_w0};
        static constexpr Field timeout{"TIMEOUT", 14, 1, Access::rc_w0};     ///< not on every part
        static constexpr Field smbalert{"SMBALERT", 15, 1, Access::rc_w0};   ///< not on every part
        static constexpr Field fields[]{sb,   addr, btf, add10, stopf,  rxne,    txe,
                                        berr, arlo, af,  ovr,   pecerr, timeout, smbalert};
        static constexpr Field small_fields[]{sb, addr, btf, add10, stopf, rxne, txe, berr, arlo, af, ovr, pecerr};
        static constexpr Register reg{"STAR1", 0x14, 0x00000000, fields};
        static constexpr Register small_reg{"STAR1", 0x14, 0x00000000, small_fields};
    };

    /// Status register 2 (19.12.7). Reading it after STAR1 clears ADDR.
    struct Star2 {
        static constexpr Field msl{"MSL", 0, 1, Access::r};       ///< 1 = controller mode
        static constexpr Field busy{"BUSY", 1, 1, Access::r};     ///< follows the wires with PE clear too
        static constexpr Field tra{"TRA", 2, 1, Access::r};       ///< 1 = data bytes go out
        static constexpr Field gencall{"GENCALL", 4, 1, Access::r};
        static constexpr Field smbdefault{"SMBDEFAULT", 5, 1, Access::r};    ///< not on every part
        static constexpr Field smbhost{"SMBHOST", 6, 1, Access::r};          ///< not on every part
        static constexpr Field dualf{"DUALF", 7, 1, Access::r};   ///< OADDR2 matched
        static constexpr Field pec{"PEC", 8, 8, Access::r};
        static constexpr Field fields[]{msl, busy, tra, gencall, smbdefault, smbhost, dualf, pec};
        static constexpr Field small_fields[]{msl, busy, tra, gencall, dualf, pec};
        static constexpr Register reg{"STAR2", 0x18, 0x00000000, fields};
        static constexpr Register small_reg{"STAR2", 0x18, 0x00000000, small_fields};
    };

    /// Clock register (19.12.8), a controller's alone.
    struct Ckcfgr {
        static constexpr Field ccr{"CCR", 0, 12};                 ///< in periods of the bus clock
        static constexpr Field duty{"DUTY", 14};                  ///< fast mode: low to high 2, or 16 to 9
        static constexpr Field fs{"FS", 15};                      ///< F/S: fast mode
        static constexpr Field fields[]{ccr, duty, fs};
        static constexpr Register reg{"CKCFGR", 0x1C, 0x00000000, fields};
    };

    /// Rise time register (19.12.9), not on every part: the longest rise of SCL
    /// in periods of the bus clock, plus one.
    struct Rtr {
        static constexpr Field trise{"TRISE", 0, 6, disabled};
        static constexpr Field fields[]{trise};
        static constexpr Register reg{"RTR", 0x20, 0x00000002, fields};
    };

    /// The CH32V203's and the CH32V303's block, whole.
    static constexpr Register registers[]{Ctlr1::reg, Ctlr2::reg, Oaddr1::reg, Oaddr2::reg, Datar::reg,
                                          Star1::reg, Star2::reg, Ckcfgr::reg, Rtr::reg};
    static constexpr RegisterBlock block{"i2c_v1", 0x24, registers};
    /// The CH32X035's: no RTR, and of the SMBus ENARP alone.
    static constexpr Register arp_registers[]{Ctlr1::arp_reg,   Ctlr2::reg,       Oaddr1::reg, Oaddr2::reg, Datar::reg,
                                              Star1::small_reg, Star2::small_reg, Ckcfgr::reg};
    static constexpr RegisterBlock arp_block{"i2c_v1", 0x24, arp_registers};
    /// The CH32V003's and the CH32V006's: nothing of the SMBus.
    static constexpr Register small_registers[]{Ctlr1::small_reg, Ctlr2::reg,       Oaddr1::reg, Oaddr2::reg, Datar::reg,
                                                Star1::small_reg, Star2::small_reg, Ckcfgr::reg};
    static constexpr RegisterBlock small_block{"i2c_v1", 0x24, small_registers};

    /// The block's map: `Word` is a memory-mapped register on a chip and a
    /// model's word on the host. RTR's place is past the end of the block on a
    /// part without it.
    template <typename Word>
    struct Block {
        Word CTLR1;
        Word CTLR2;
        Word OADDR1;
        Word OADDR2;
        Word DATAR;
        Word STAR1;
        Word STAR2;
        Word CKCFGR;
        Word RTR;
    };
};

static_assert(well_formed(WchI2cV1Regs::block) && well_formed(WchI2cV1Regs::arp_block) &&
              well_formed(WchI2cV1Regs::small_block));
static_assert(WchI2cV1Regs::disabled.mask == WchI2cV1Regs::Ctlr1::pe);
static_assert(offsetof(WchI2cV1Regs::Block<MmioWord>, DATAR) == WchI2cV1Regs::Datar::reg.offset &&
              offsetof(WchI2cV1Regs::Block<MmioWord>, STAR2) == WchI2cV1Regs::Star2::reg.offset &&
              offsetof(WchI2cV1Regs::Block<MmioWord>, RTR) == WchI2cV1Regs::Rtr::reg.offset &&
              sizeof(WchI2cV1Regs::Block<MmioWord>) == WchI2cV1Regs::block.size,
              "the map and the description put a register at one offset");

} // namespace brio
