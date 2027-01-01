/*
 * usart_v1.hpp
 *
 * The registers of the USART of WCH's CH32 parts: one status register, one
 * data register, no FIFO, and flags cleared by reading. The CH32V003 and
 * CH32V00x, the CH32V203 and CH32V303 and the CH32X035 carry it. This file is
 * the description the driver (brio/wch/usart_v1.hpp), the host's model
 * (brio/host/sim_wch_usart_v1.hpp) and the bench suite are written against,
 * in the words of util/register.hpp, every register and field by WCH's name.
 *
 * The source is the manual, read in four copies: CH32FV2x_V3xRM V2.3 chapter
 * 18, CH32V00XRM V1.5 chapter 14, CH32V003RM V1.9 chapter 12 and CH32X035RM
 * V1.8 chapter 14. Section numbers below are the first one's. WCH's device
 * headers, which this repository may not carry, were compared with it field by
 * field (test/wch_registers says how, and lists where one of them disagrees).
 *
 * TWO REGISTERS THAT A READ CHANGES. PE, FE, NE, ORE and IDLE are cleared by a
 * read of STATR followed by a read of DATAR, and nothing else clears them
 * (18.10.1). A DMA channel's read of DATAR counts, and arrives between two of
 * the program's; which flags it takes with it is measured, and told at the top
 * of the driver.
 *
 * NOT EVERY PART HAS EVERY FIELD; which has what is the chip's table's to say:
 *  - CLKEN, CPOL, CPHA, LBCL, SCEN, NACK and GT are reserved in the CH32V00x's
 *    chapter (CH32V00XRM 14.8.5 to 14.8.7), and serve a USART alone, not a
 *    UART, where a part has both (chapter 18's opening);
 *  - MS_ERR, RX_BUSY, M_EXT and the whole of CTLR4 belong to the CH32V303 and
 *    its kin, and there to the lots whose number has a sixth digit from the
 *    end that is not zero (the notes of 18.10.1, 18.10.4 and 18.10.8).
 *
 * WHAT IS LOCKED. CPOL, CPHA and LBCL are written with TE and RE clear (18.4),
 * and RWU is not to be written under an address mark's wake while RXNE stands
 * (18.10.4, note 2) - a rule on two registers, which the driver's verb keeps.
 *
 * The manual describes each register as 32 bits wide with the upper half
 * reserved; the driver makes every access of 32 bits.
 */

#pragma once

#include <stddef.h>

#include "util/register.hpp"

namespace brio {

struct WchUsartV1Regs {
    static constexpr Lock running{"TE or RE", 0x0C, 3u << 2};

    /// Status register (18.10.1).
    struct Statr {
        static constexpr Field pe{"PE", 0, 1, Access::r};
        static constexpr Field fe{"FE", 1, 1, Access::r};
        static constexpr Field ne{"NE", 2, 1, Access::r};
        static constexpr Field ore{"ORE", 3, 1, Access::r};
        static constexpr Field idle{"IDLE", 4, 1, Access::r};       ///< once per silence: RXNE comes before the next one
        static constexpr Field rxne{"RXNE", 5, 1, Access::rc_w0};
        static constexpr Field tc{"TC", 6, 1, Access::rc_w0};
        static constexpr Field txe{"TXE", 7, 1, Access::r};
        static constexpr Field lbd{"LBD", 8, 1, Access::rc_w0};
        static constexpr Field cts{"CTS", 9, 1, Access::rc_w0};     ///< the pad has toggled; its level is nowhere to be read
        static constexpr Field rx_busy{"RX_BUSY", 10, 1, Access::r};
        static constexpr Field ms_err{"MS_ERR", 11, 1, Access::r};
        static constexpr Field fields[]{pe, fe, ne, ore, idle, rxne, tc, txe, lbd, cts, rx_busy, ms_err};
        static constexpr Register reg{"STATR", 0x00, 0x000000C0, fields};
    };

    /// Data register (18.10.2): two registers at one address, the received
    /// character read and the one to send written. With the parity on, the
    /// top bit of the word is the parity (18.2), received or put in by the
    /// hardware.
    struct Datar {
        static constexpr Field dr{"DR", 0, 9, Access::port};
        static constexpr Field fields[]{dr};
        static constexpr Register reg{"DATAR", 0x04, 0x00000000, fields};
    };

    /// Baud rate register (18.10.3): the divider in sixteenths of a bit's
    /// clock count, so that the whole register is clock / baud.
    struct Brr {
        static constexpr Field div_fraction{"DIV_Fraction", 0, 4};
        static constexpr Field div_mantissa{"DIV_Mantissa", 4, 12};
        static constexpr Field fields[]{div_fraction, div_mantissa};
        static constexpr Register reg{"BRR", 0x08, 0x00000000, fields};
    };

    /// Control register 1 (18.10.4).
    struct Ctlr1 {
        static constexpr Field sbk{"SBK", 0};                       ///< the hardware takes it back in the break's stop bit
        static constexpr Field rwu{"RWU", 1};                       ///< mute; the hardware writes it too
        static constexpr Field re{"RE", 2};
        static constexpr Field te{"TE", 3};
        static constexpr Field idleie{"IDLEIE", 4};
        static constexpr Field rxneie{"RXNEIE", 5};                 ///< ORE raises it too
        static constexpr Field tcie{"TCIE", 6};
        static constexpr Field txeie{"TXEIE", 7};
        static constexpr Field peie{"PEIE", 8};
        static constexpr Field ps{"PS", 9};                         ///< 0 = even, 1 = odd
        static constexpr Field pce{"PCE", 10};
        static constexpr Field wake{"WAKE", 11};                    ///< out of mute mode by 0 = idle line, 1 = address mark
        static constexpr Field m{"M", 12};                          ///< the word: 0 = 8 bits, 1 = 9, the parity among them
        static constexpr Field ue{"UE", 13};
        static constexpr Field m_ext{"M_EXT", 14, 2};               ///< 00 = M decides, 01 = 7 bits, 10 = 6, 11 = 5
        static constexpr Field fields[]{sbk, rwu, re, te, idleie, rxneie, tcie, txeie, peie, ps, pce, wake, m, ue, m_ext};
        static constexpr Register reg{"CTLR1", 0x0C, 0x00000000, fields};
    };

    /// Control register 2 (18.10.5). LBCL: the manuals do not agree. 0 leaves
    /// the last data bit's pulse out in CH32V003RM 12.10.5, and puts it out in
    /// 18.10.5 and in CH32X035RM 14.10.5; the CH32V203C8T6, where it was
    /// measured, does the first.
    struct Ctlr2 {
        static constexpr Field add{"ADD", 0, 4};
        static constexpr Field lbdl{"LBDL", 5};                     ///< a LIN break is 0 = 10 bits, 1 = 11
        static constexpr Field lbdie{"LBDIE", 6};
        static constexpr Field lbcl{"LBCL", 8, 1, running};
        static constexpr Field cpha{"CPHA", 9, 1, running};
        static constexpr Field cpol{"CPOL", 10, 1, running};
        static constexpr Field clken{"CLKEN", 11};
        static constexpr Field stop{"STOP", 12, 2};                 ///< 00 = 1 bit, 01 = 0.5, 10 = 2, 11 = 1.5
        static constexpr Field linen{"LINEN", 14};
        static constexpr Field fields[]{add, lbdl, lbdie, lbcl, cpha, cpol, clken, stop, linen};
        static constexpr Register reg{"CTLR2", 0x10, 0x00000000, fields};
    };

    /// Control register 3 (18.10.6).
    struct Ctlr3 {
        static constexpr Field eie{"EIE", 0};                       ///< FE, NE and ORE, and with DMAR = 1 alone
        static constexpr Field iren{"IREN", 1};
        static constexpr Field irlp{"IRLP", 2};
        static constexpr Field hdsel{"HDSEL", 3};
        static constexpr Field nack{"NACK", 4};
        static constexpr Field scen{"SCEN", 5};
        static constexpr Field dmar{"DMAR", 6};
        static constexpr Field dmat{"DMAT", 7};
        static constexpr Field rtse{"RTSE", 8};
        static constexpr Field ctse{"CTSE", 9};
        static constexpr Field ctsie{"CTSIE", 10};
        static constexpr Field fields[]{eie, iren, irlp, hdsel, nack, scen, dmar, dmat, rtse, ctse, ctsie};
        static constexpr Register reg{"CTLR3", 0x14, 0x00000000, fields};
    };

    /// Guard time and prescaler register (18.10.7).
    struct Gpr {
        static constexpr Field psc{"PSC", 0, 8};                    ///< a smartcard's is five bits, in steps of 2
        static constexpr Field gt{"GT", 8, 8};
        static constexpr Field fields[]{psc, gt};
        static constexpr Register reg{"GPR", 0x18, 0x00000000, fields};
    };

    /// Control register 4 (18.10.8), of the lots named above.
    struct Ctlr4 {
        static constexpr Field ms_errie{"MS_ERRIE", 1};
        static constexpr Field check_sel{"CHECK_SEL", 2, 2};        ///< 0x = off, 10 = mark, 11 = space
        static constexpr Field fields[]{ms_errie, check_sel};
        static constexpr Register reg{"CTLR4", 0x1C, 0x00000000, fields};
    };

    static constexpr Register registers[]{Statr::reg, Datar::reg, Brr::reg,  Ctlr1::reg,
                                          Ctlr2::reg, Ctlr3::reg, Gpr::reg, Ctlr4::reg};
    static constexpr RegisterBlock block{"usart_v1", 0x20, registers};

    /// The block's map: `Word` is a memory-mapped register on a chip and a
    /// model's word on the host.
    template <typename Word>
    struct Block {
        Word STATR;
        Word DATAR;
        Word BRR;
        Word CTLR1;
        Word CTLR2;
        Word CTLR3;
        Word GPR;
        Word CTLR4;
    };
};

static_assert(well_formed(WchUsartV1Regs::block));
static_assert(WchUsartV1Regs::running.offset == WchUsartV1Regs::Ctlr1::reg.offset &&
              WchUsartV1Regs::running.mask == (WchUsartV1Regs::Ctlr1::te | WchUsartV1Regs::Ctlr1::re));
static_assert(offsetof(WchUsartV1Regs::Block<MmioWord>, DATAR) == WchUsartV1Regs::Datar::reg.offset &&
              offsetof(WchUsartV1Regs::Block<MmioWord>, BRR) == WchUsartV1Regs::Brr::reg.offset &&
              offsetof(WchUsartV1Regs::Block<MmioWord>, CTLR1) == WchUsartV1Regs::Ctlr1::reg.offset &&
              offsetof(WchUsartV1Regs::Block<MmioWord>, CTLR2) == WchUsartV1Regs::Ctlr2::reg.offset &&
              offsetof(WchUsartV1Regs::Block<MmioWord>, CTLR3) == WchUsartV1Regs::Ctlr3::reg.offset &&
              offsetof(WchUsartV1Regs::Block<MmioWord>, GPR) == WchUsartV1Regs::Gpr::reg.offset &&
              offsetof(WchUsartV1Regs::Block<MmioWord>, CTLR4) == WchUsartV1Regs::Ctlr4::reg.offset &&
              sizeof(WchUsartV1Regs::Block<MmioWord>) == WchUsartV1Regs::block.size,
              "the map and the description put a register at one offset");

} // namespace brio
