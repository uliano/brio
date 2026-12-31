/*
 * usart_v2.hpp
 *
 * The registers of ST's USART, version 2: the one with a status register
 * and a data register, no FIFO, and flags cleared by reading. The STM32F4
 * carries it. This file is the description the driver
 * (brio/st/usart_v2.hpp), the host's model (brio/host/sim_usart_v2.hpp)
 * and the bench suite are written against, in the words of
 * util/register.hpp.
 *
 * The source is the manual, read in four copies: RM0390 Rev 6 section 25.6
 * (STM32F446), RM0090 Rev 22 section 30.6 (STM32F42x), RM0383 Rev 4
 * section 19.6 (STM32F411) and RM0386 Rev 6 section 30.6 (STM32F469).
 * Section numbers below are RM0390's; the others number the registers in
 * the same order. The device headers and the SVD files of the family were
 * compared with it field by field (test/st_registers says how, and lists
 * where one of them disagrees and which source is right).
 *
 * TWO REGISTERS THAT A READ CHANGES. PE, FE, NF, ORE and IDLE are cleared by
 * a read of SR followed by a read of DR, and nothing else clears them (a
 * write of DR after that read clears PE too, 25.6.1); TC goes by a read of
 * SR followed by a write of DR, or by a 0 written to it. So a read of SR
 * arms what the next access of DR clears, whoever makes it - and a DMA's
 * access of DR arrives between two of the program's.
 *
 * NOT EVERY INSTANCE HAS EVERY FIELD: a UART reserves CLKEN, CPOL, CPHA,
 * LBCL, SCEN, NACK and GT (the notes of 25.6.5 to 25.6.7), and CTS, CTSE,
 * CTSIE and RTSE where the chip's table of features gives it no flow
 * control. Which instance has what is the chip's table's to say.
 *
 * WHAT IS LOCKED. Three bits carry a note that names a lock: CPOL, CPHA and
 * LBCL are written with TE = 0 (25.6.5) and with RE = 0 as well (25.4.9),
 * and the description takes the stricter. The manual's other rules are about
 * a frame on the wire and not about a bit: M is left alone during a transfer
 * (25.6.4), BRR during a communication (25.4.4), TE through a transmission
 * (25.4.2) and RE through a reception (25.4.3).
 */

#pragma once

#include <stddef.h>

#include "util/register.hpp"

namespace brio {

struct UsartV2Regs {
    static constexpr Lock running{"TE or RE", 0x0C, 3u << 2};

    /// Status register (25.6.1). Out of reset TXE and TC stand; the four
    /// manuals print that value in three ways, the register map in one.
    struct Sr {
        static constexpr Field pe{"PE", 0, 1, Access::r};
        static constexpr Field fe{"FE", 1, 1, Access::r};
        static constexpr Field nf{"NF", 2, 1, Access::r};         ///< the headers spell it NE
        static constexpr Field ore{"ORE", 3, 1, Access::r};
        static constexpr Field idle{"IDLE", 4, 1, Access::r};     ///< once per silence: RXNE comes before the next one
        static constexpr Field rxne{"RXNE", 5, 1, Access::rc_w0};
        static constexpr Field tc{"TC", 6, 1, Access::rc_w0};
        static constexpr Field txe{"TXE", 7, 1, Access::r};
        static constexpr Field lbd{"LBD", 8, 1, Access::rc_w0};
        static constexpr Field cts{"CTS", 9, 1, Access::rc_w0};   ///< the pad has toggled; its level is nowhere to be read
        static constexpr Field fields[]{pe, fe, nf, ore, idle, rxne, tc, txe, lbd, cts};
        static constexpr Register reg{"SR", 0x00, 0x000000C0, fields};
    };

    /// Data register (25.6.2): two registers at one address, the received
    /// character read and the one to send written. With the parity on, the
    /// top bit of the word is the parity, received or put in by the hardware.
    struct Dr {
        static constexpr Field dr{"DR", 0, 9, Access::port};
        static constexpr Field fields[]{dr};
        static constexpr Register reg{"DR", 0x04, 0x00000000, fields};
    };

    /// Baud rate register (25.6.3): USARTDIV in sixteenths, or with OVER8 = 1
    /// a mantissa and three bits of eighths, DIV_Fraction[3] kept clear.
    struct Brr {
        static constexpr Field div_fraction{"DIV_FRACTION", 0, 4};
        static constexpr Field div_mantissa{"DIV_MANTISSA", 4, 12};
        static constexpr Field fields[]{div_fraction, div_mantissa};
        static constexpr Register reg{"BRR", 0x08, 0x00000000, fields};
    };

    /// Control register 1 (25.6.4).
    struct Cr1 {
        static constexpr Field sbk{"SBK", 0};                     ///< the hardware takes it back in the break's stop bit
        static constexpr Field rwu{"RWU", 1};                     ///< mute; the hardware writes it too
        static constexpr Field re{"RE", 2};
        static constexpr Field te{"TE", 3};
        static constexpr Field idleie{"IDLEIE", 4};
        static constexpr Field rxneie{"RXNEIE", 5};               ///< ORE raises it too
        static constexpr Field tcie{"TCIE", 6};
        static constexpr Field txeie{"TXEIE", 7};
        static constexpr Field peie{"PEIE", 8};
        static constexpr Field ps{"PS", 9};                       ///< 0 = even, 1 = odd
        static constexpr Field pce{"PCE", 10};
        static constexpr Field wake{"WAKE", 11};                  ///< out of mute mode by 0 = idle line, 1 = address mark
        static constexpr Field m{"M", 12};                        ///< the word: 0 = 8 bits, 1 = 9, the parity among them
        static constexpr Field ue{"UE", 13};
        static constexpr Field over8{"OVER8", 15};                ///< held at 0 in the smartcard, IrDA and LIN modes
        static constexpr Field fields[]{sbk, rwu, re, te, idleie, rxneie, tcie, txeie, peie, ps, pce, wake, m, ue, over8};
        static constexpr Register reg{"CR1", 0x0C, 0x00000000, fields};
    };

    /// Control register 2 (25.6.5).
    struct Cr2 {
        static constexpr Field add{"ADD", 0, 4};
        static constexpr Field lbdl{"LBDL", 5};                   ///< a LIN break is 0 = 10 bits, 1 = 11
        static constexpr Field lbdie{"LBDIE", 6};
        static constexpr Field lbcl{"LBCL", 8, 1, running};
        static constexpr Field cpha{"CPHA", 9, 1, running};
        static constexpr Field cpol{"CPOL", 10, 1, running};
        static constexpr Field clken{"CLKEN", 11};
        static constexpr Field stop{"STOP", 12, 2};               ///< 00 = 1 bit, 01 = 0.5, 10 = 2, 11 = 1.5
        static constexpr Field linen{"LINEN", 14};
        static constexpr Field fields[]{add, lbdl, lbdie, lbcl, cpha, cpol, clken, stop, linen};
        static constexpr Register reg{"CR2", 0x10, 0x00000000, fields};
    };

    /// Control register 3 (25.6.6).
    struct Cr3 {
        static constexpr Field eie{"EIE", 0};                     ///< FE, NF and ORE, and with DMAR = 1 alone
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
        static constexpr Field onebit{"ONEBIT", 11};
        static constexpr Field fields[]{eie, iren, irlp, hdsel, nack, scen, dmar, dmat, rtse, ctse, ctsie, onebit};
        static constexpr Register reg{"CR3", 0x14, 0x00000000, fields};
    };

    /// Guard time and prescaler register (25.6.7).
    struct Gtpr {
        static constexpr Field psc{"PSC", 0, 8};                  ///< a smartcard's is five bits, in steps of 2
        static constexpr Field gt{"GT", 8, 8};
        static constexpr Field fields[]{psc, gt};
        static constexpr Register reg{"GTPR", 0x18, 0x00000000, fields};
    };

    static constexpr Register registers[]{Sr::reg, Dr::reg, Brr::reg, Cr1::reg, Cr2::reg, Cr3::reg, Gtpr::reg};
    static constexpr RegisterBlock block{"usart_v2", 0x1C, registers};

    /// The block's map: `Word` is a memory-mapped register on a chip and a
    /// model's word on the host.
    template <typename Word>
    struct Block {
        Word SR;
        Word DR;
        Word BRR;
        Word CR1;
        Word CR2;
        Word CR3;
        Word GTPR;
    };
};

static_assert(well_formed(UsartV2Regs::block));
static_assert(UsartV2Regs::running.offset == UsartV2Regs::Cr1::reg.offset &&
              UsartV2Regs::running.mask == (UsartV2Regs::Cr1::te | UsartV2Regs::Cr1::re));
static_assert(offsetof(UsartV2Regs::Block<MmioWord>, DR) == UsartV2Regs::Dr::reg.offset &&
              offsetof(UsartV2Regs::Block<MmioWord>, BRR) == UsartV2Regs::Brr::reg.offset &&
              offsetof(UsartV2Regs::Block<MmioWord>, CR1) == UsartV2Regs::Cr1::reg.offset &&
              offsetof(UsartV2Regs::Block<MmioWord>, CR3) == UsartV2Regs::Cr3::reg.offset &&
              offsetof(UsartV2Regs::Block<MmioWord>, GTPR) == UsartV2Regs::Gtpr::reg.offset &&
              sizeof(UsartV2Regs::Block<MmioWord>) == UsartV2Regs::block.size,
              "the map and the description put a register at one offset");

} // namespace brio
