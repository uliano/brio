/*
 * usart_v4.hpp
 *
 * The registers of ST's USART, version 4: the one with a FIFO each way, a
 * clock prescaler and a synchronous slave mode. The STM32G0, the STM32G4
 * and the STM32H5 carry it. This file is the description the driver
 * (brio/st/usart_v4.hpp), the host's model (brio/host/sim_usart_v4.hpp)
 * and the bench suite are written against, in the words of
 * util/register.hpp. The low-power UART beside it has a description of
 * its own (brio/st/regs/lpuart_v4.hpp): the same registers with fewer
 * fields and a wider divisor.
 *
 * The source is the manual, read in three copies: RM0444 Rev 6 section
 * 33.8 (STM32G0), RM0440 Rev 9 section 40.8 (STM32G4) and RM0481 Rev 5
 * section 56.8 (STM32H5). Section numbers below are RM0444's; RM0440's
 * 40.8.n is 33.8.n, and RM0481 numbers every register after CR3 one
 * higher, because it prints CR3 twice. The device headers and the SVD
 * files of the three families were compared with it field by field
 * (test/st_registers says how, and lists where one of them disagrees and
 * which source is right).
 *
 * TWO VIEWS OF CR1, CR3 AND ISR. The manual prints CR1 and ISR (RM0481
 * CR3 too) once for FIFO mode and once for FIFOEN = 0. The second view is
 * the first with the FIFO's own fields reserved, and two bits keep their
 * position and their use under another name: RXFNE is RXNE and TXFNF is
 * TXE, and their enables alike. One register is described here, with every
 * field of the first view and the two shorter names.
 *
 * NOT EVERY INSTANCE HAS EVERY FIELD: a basic instance reserves the bits
 * of what it lacks (33.4, "USART implementation"). Which instance has
 * what is the chip's table's to say.
 *
 * The locks are the manual's notes: "can only be written when the USART is
 * disabled (UE = 0)". Where the copies differ the description takes the
 * stricter one: the two FIFO thresholds carry the note in RM0481 56.8.4
 * alone, CLKEN in RM0444 and RM0440 alone; ADD may be written with RE = 0
 * too in RM0444 33.8.3 and not in RM0481 56.8.3; ABRMOD may be written
 * with ABREN = 0 too, which one lock cannot say.
 */

#pragma once

#include <stddef.h>

#include "util/register.hpp"

namespace brio {

struct UsartV4Regs {
    static constexpr Lock disabled{"UE", 0x00, 1u << 0};

    /// Control register 1 (33.8.1, 33.8.2).
    struct Cr1 {
        static constexpr Field ue{"UE", 0};                       ///< 0 resets every flag of ISR and both DMA requests
        static constexpr Field uesm{"UESM", 1};
        static constexpr Field re{"RE", 2};
        static constexpr Field te{"TE", 3};
        static constexpr Field idleie{"IDLEIE", 4};
        static constexpr Field rxneie{"RXNEIE", 5};               ///< RXFNEIE with the FIFO on; ORE raises it too
        static constexpr Field tcie{"TCIE", 6};
        static constexpr Field txeie{"TXEIE", 7};                 ///< TXFNFIE with the FIFO on
        static constexpr Field peie{"PEIE", 8};
        static constexpr Field ps{"PS", 9, 1, disabled};          ///< 0 = even, 1 = odd
        static constexpr Field pce{"PCE", 10, 1, disabled};
        static constexpr Field wake{"WAKE", 11, 1, disabled};     ///< out of mute mode by 0 = idle line, 1 = address mark
        static constexpr Field m0{"M0", 12, 1, disabled};         ///< M[1:0]: 00 = 8 bits, 01 = 9, 10 = 7
        static constexpr Field mme{"MME", 13};
        static constexpr Field cmie{"CMIE", 14};
        static constexpr Field over8{"OVER8", 15, 1, disabled};
        static constexpr Field dedt{"DEDT", 16, 5, disabled};     ///< sample times
        static constexpr Field deat{"DEAT", 21, 5, disabled};
        static constexpr Field rtoie{"RTOIE", 26};
        static constexpr Field eobie{"EOBIE", 27};
        static constexpr Field m1{"M1", 28, 1, disabled};
        static constexpr Field fifoen{"FIFOEN", 29, 1, disabled};
        static constexpr Field txfeie{"TXFEIE", 30};
        static constexpr Field rxffie{"RXFFIE", 31};
        static constexpr Field fields[]{ue,  uesm, re,    te,   idleie, rxneie, tcie,  txeie, peie, ps,     pce,    wake,
                                        m0,  mme,  cmie,  over8, dedt,  deat,   rtoie, eobie, m1,   fifoen, txfeie, rxffie};
        static constexpr Register reg{"CR1", 0x00, 0x00000000, fields};
    };

    /// Control register 2 (33.8.3).
    struct Cr2 {
        static constexpr Field slven{"SLVEN", 0, 1, disabled};
        static constexpr Field dis_nss{"DIS_NSS", 3, 1, disabled};
        static constexpr Field addm7{"ADDM7", 4, 1, disabled};
        static constexpr Field lbdl{"LBDL", 5, 1, disabled};      ///< a LIN break is 0 = 10 bits, 1 = 11
        static constexpr Field lbdie{"LBDIE", 6};
        static constexpr Field lbcl{"LBCL", 8, 1, disabled};
        static constexpr Field cpha{"CPHA", 9, 1, disabled};
        static constexpr Field cpol{"CPOL", 10, 1, disabled};
        static constexpr Field clken{"CLKEN", 11, 1, disabled};
        static constexpr Field stop{"STOP", 12, 2, disabled};     ///< 00 = 1 bit, 01 = 0.5, 10 = 2, 11 = 1.5
        static constexpr Field linen{"LINEN", 14, 1, disabled};
        static constexpr Field swap{"SWAP", 15, 1, disabled};
        static constexpr Field rxinv{"RXINV", 16, 1, disabled};
        static constexpr Field txinv{"TXINV", 17, 1, disabled};
        static constexpr Field datainv{"DATAINV", 18, 1, disabled};
        static constexpr Field msbfirst{"MSBFIRST", 19, 1, disabled};
        static constexpr Field abren{"ABREN", 20};
        static constexpr Field abrmod{"ABRMOD", 21, 2, disabled};
        static constexpr Field rtoen{"RTOEN", 23};
        static constexpr Field add{"ADD", 24, 8, disabled};
        static constexpr Field fields[]{slven, dis_nss, addm7, lbdl,  lbdie, lbcl,    cpha,     cpol,  clken,  stop,
                                        linen, swap,    rxinv, txinv, datainv, msbfirst, abren, abrmod, rtoen, add};
        static constexpr Register reg{"CR2", 0x04, 0x00000000, fields};
    };

    /// Control register 3 (33.8.4). SCARCNT may be written 0, and nothing
    /// else, under UE too: it stops a smartcard's retries.
    struct Cr3 {
        static constexpr Field eie{"EIE", 0};
        static constexpr Field iren{"IREN", 1, 1, disabled};
        static constexpr Field irlp{"IRLP", 2, 1, disabled};
        static constexpr Field hdsel{"HDSEL", 3, 1, disabled};
        static constexpr Field nack{"NACK", 4, 1, disabled};
        static constexpr Field scen{"SCEN", 5, 1, disabled};
        static constexpr Field dmar{"DMAR", 6};
        static constexpr Field dmat{"DMAT", 7};
        static constexpr Field rtse{"RTSE", 8, 1, disabled};
        static constexpr Field ctse{"CTSE", 9, 1, disabled};
        static constexpr Field ctsie{"CTSIE", 10};
        static constexpr Field onebit{"ONEBIT", 11, 1, disabled};
        static constexpr Field ovrdis{"OVRDIS", 12, 1, disabled};
        static constexpr Field ddre{"DDRE", 13, 1, disabled};
        static constexpr Field dem{"DEM", 14, 1, disabled};
        static constexpr Field dep{"DEP", 15, 1, disabled};       ///< DE is active 0 = high, 1 = low
        static constexpr Field scarcnt{"SCARCNT", 17, 3, disabled};
        static constexpr Field wus{"WUS", 20, 2, disabled};       ///< 00 = address match, 10 = start bit, 11 = RXNE
        static constexpr Field wufie{"WUFIE", 22};
        static constexpr Field txftie{"TXFTIE", 23};
        static constexpr Field tcbgtie{"TCBGTIE", 24};
        static constexpr Field rxftcfg{"RXFTCFG", 25, 3, disabled};   ///< 1/8, 1/4, 1/2, 3/4, 7/8 received, 101 = full
        static constexpr Field rxftie{"RXFTIE", 28};
        static constexpr Field txftcfg{"TXFTCFG", 29, 3, disabled};   ///< the same eighths empty, 101 = all empty
        static constexpr Field fields[]{eie,  iren, irlp, hdsel, nack, scen,    dmar, dmat,  rtse,   ctse,    ctsie, onebit,
                                        ovrdis, ddre, dem, dep,  scarcnt, wus, wufie, txftie, tcbgtie, rxftcfg, rxftie, txftcfg};
        static constexpr Register reg{"CR3", 0x08, 0x00000000, fields};
    };

    /// Baud rate register (33.8.5): USARTDIV as it is with OVER8 = 0; with
    /// OVER8 = 1 its low four bits shifted right by one, BRR[3] kept clear.
    /// The auto baud rate detection writes it too.
    struct Brr {
        static constexpr Field brr{"BRR", 0, 16, disabled};
        static constexpr Field fields[]{brr};
        static constexpr Register reg{"BRR", 0x0C, 0x00000000, fields};
    };

    /// Guard time and prescaler register (33.8.6).
    struct Gtpr {
        static constexpr Field psc{"PSC", 0, 8, disabled};
        static constexpr Field gt{"GT", 8, 8, disabled};
        static constexpr Field fields[]{psc, gt};
        static constexpr Register reg{"GTPR", 0x10, 0x00000000, fields};
    };

    /// Receiver timeout register (33.8.7). It may be written at any time:
    /// a value the counter has already passed raises RTOF.
    struct Rtor {
        static constexpr Field rto{"RTO", 0, 24};                 ///< bit times
        static constexpr Field blen{"BLEN", 24, 8};
        static constexpr Field fields[]{rto, blen};
        static constexpr Register reg{"RTOR", 0x14, 0x00000000, fields};
    };

    /// Request register (33.8.8).
    struct Rqr {
        static constexpr Field abrrq{"ABRRQ", 0, 1, Access::w};
        static constexpr Field sbkrq{"SBKRQ", 1, 1, Access::w};
        static constexpr Field mmrq{"MMRQ", 2, 1, Access::w};
        static constexpr Field rxfrq{"RXFRQ", 3, 1, Access::w};
        static constexpr Field txfrq{"TXFRQ", 4, 1, Access::w};
        static constexpr Field fields[]{abrrq, sbkrq, mmrq, rxfrq, txfrq};
        static constexpr Register reg{"RQR", 0x18, 0x00000000, fields};
    };

    /// Interrupt and status register (33.8.9, 33.8.10). The reset value is
    /// the one of FIFOEN = 0, which is how a reset leaves the block.
    struct Isr {
        static constexpr Field pe{"PE", 0, 1, Access::r};
        static constexpr Field fe{"FE", 1, 1, Access::r};
        static constexpr Field ne{"NE", 2, 1, Access::r};
        static constexpr Field ore{"ORE", 3, 1, Access::r};
        static constexpr Field idle{"IDLE", 4, 1, Access::r};
        static constexpr Field rxne{"RXNE", 5, 1, Access::r};     ///< RXFNE with the FIFO on
        static constexpr Field tc{"TC", 6, 1, Access::r};
        static constexpr Field txe{"TXE", 7, 1, Access::r};       ///< TXFNF with the FIFO on
        static constexpr Field lbdf{"LBDF", 8, 1, Access::r};
        static constexpr Field ctsif{"CTSIF", 9, 1, Access::r};
        static constexpr Field cts{"CTS", 10, 1, Access::r};      ///< the pad's level inverted
        static constexpr Field rtof{"RTOF", 11, 1, Access::r};
        static constexpr Field eobf{"EOBF", 12, 1, Access::r};
        static constexpr Field udr{"UDR", 13, 1, Access::r};
        static constexpr Field abre{"ABRE", 14, 1, Access::r};
        static constexpr Field abrf{"ABRF", 15, 1, Access::r};
        static constexpr Field busy{"BUSY", 16, 1, Access::r};
        static constexpr Field cmf{"CMF", 17, 1, Access::r};
        static constexpr Field sbkf{"SBKF", 18, 1, Access::r};
        static constexpr Field rwu{"RWU", 19, 1, Access::r};
        static constexpr Field wuf{"WUF", 20, 1, Access::r};
        static constexpr Field teack{"TEACK", 21, 1, Access::r};
        static constexpr Field reack{"REACK", 22, 1, Access::r};
        static constexpr Field txfe{"TXFE", 23, 1, Access::r};
        static constexpr Field rxff{"RXFF", 24, 1, Access::r};
        static constexpr Field tcbgt{"TCBGT", 25, 1, Access::r};
        static constexpr Field rxft{"RXFT", 26, 1, Access::r};
        static constexpr Field txft{"TXFT", 27, 1, Access::r};
        static constexpr Field fields[]{pe,   fe,   ne,   ore, idle, rxne, tc,    txe,   lbdf, ctsif, cts,   rtof, eobf, udr,
                                        abre, abrf, busy, cmf, sbkf, rwu,  wuf,   teack, reack, txfe, rxff, tcbgt, rxft, txft};
        static constexpr Register reg{"ISR", 0x1C, 0x000000C0, fields};
    };

    /// Interrupt flag clear register (33.8.11).
    struct Icr {
        static constexpr Field pecf{"PECF", 0, 1, Access::w};
        static constexpr Field fecf{"FECF", 1, 1, Access::w};
        static constexpr Field necf{"NECF", 2, 1, Access::w};
        static constexpr Field orecf{"ORECF", 3, 1, Access::w};
        static constexpr Field idlecf{"IDLECF", 4, 1, Access::w};
        static constexpr Field txfecf{"TXFECF", 5, 1, Access::w};
        static constexpr Field tccf{"TCCF", 6, 1, Access::w};
        static constexpr Field tcbgtcf{"TCBGTCF", 7, 1, Access::w};
        static constexpr Field lbdcf{"LBDCF", 8, 1, Access::w};
        static constexpr Field ctscf{"CTSCF", 9, 1, Access::w};
        static constexpr Field rtocf{"RTOCF", 11, 1, Access::w};
        static constexpr Field eobcf{"EOBCF", 12, 1, Access::w};
        static constexpr Field udrcf{"UDRCF", 13, 1, Access::w};
        static constexpr Field cmcf{"CMCF", 17, 1, Access::w};
        static constexpr Field wucf{"WUCF", 20, 1, Access::w};
        static constexpr Field fields[]{pecf,  fecf,  necf,  orecf, idlecf, txfecf, tccf, tcbgtcf,
                                        lbdcf, ctscf, rtocf, eobcf, udrcf,  cmcf,   wucf};
        static constexpr Register reg{"ICR", 0x20, 0x00000000, fields};
    };

    /// Receive data register (33.8.12): the way out of the receive FIFO.
    /// With the parity on, the top bit of the word is the parity received.
    struct Rdr {
        static constexpr Field rdr{"RDR", 0, 9, Access::r};
        static constexpr Field fields[]{rdr};
        static constexpr Register reg{"RDR", 0x24, 0x00000000, fields};
    };

    /// Transmit data register (33.8.13): the way into the transmit FIFO,
    /// written only while TXE stands.
    struct Tdr {
        static constexpr Field tdr{"TDR", 0, 9, Access::port};
        static constexpr Field fields[]{tdr};
        static constexpr Register reg{"TDR", 0x28, 0x00000000, fields};
    };

    /// Prescaler register (33.8.14): the kernel clock divided by 1, 2, 4,
    /// 6, 8, 10, 12, 16, 32, 64, 128 or 256; above 1011 it divides by 256.
    struct Presc {
        static constexpr Field prescaler{"PRESCALER", 0, 4, disabled};
        static constexpr Field fields[]{prescaler};
        static constexpr Register reg{"PRESC", 0x2C, 0x00000000, fields};
    };

    static constexpr Register registers[]{Cr1::reg, Cr2::reg, Cr3::reg, Brr::reg, Gtpr::reg, Rtor::reg,
                                          Rqr::reg, Isr::reg, Icr::reg, Rdr::reg, Tdr::reg,  Presc::reg};
    static constexpr RegisterBlock block{"usart_v4", 0x30, registers};

    /// The block's map: `Word` is a memory-mapped register on a chip and a
    /// model's word on the host.
    template <typename Word>
    struct Block {
        Word CR1;
        Word CR2;
        Word CR3;
        Word BRR;
        Word GTPR;
        Word RTOR;
        Word RQR;
        Word ISR;
        Word ICR;
        Word RDR;
        Word TDR;
        Word PRESC;
    };
};

static_assert(well_formed(UsartV4Regs::block));
static_assert(UsartV4Regs::disabled.mask == UsartV4Regs::Cr1::ue);
static_assert(offsetof(UsartV4Regs::Block<MmioWord>, BRR) == UsartV4Regs::Brr::reg.offset &&
              offsetof(UsartV4Regs::Block<MmioWord>, ISR) == UsartV4Regs::Isr::reg.offset &&
              offsetof(UsartV4Regs::Block<MmioWord>, TDR) == UsartV4Regs::Tdr::reg.offset &&
              offsetof(UsartV4Regs::Block<MmioWord>, PRESC) == UsartV4Regs::Presc::reg.offset &&
              sizeof(UsartV4Regs::Block<MmioWord>) == UsartV4Regs::block.size,
              "the map and the description put a register at one offset");

} // namespace brio
