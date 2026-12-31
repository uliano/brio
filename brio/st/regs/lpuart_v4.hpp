/*
 * lpuart_v4.hpp
 *
 * The registers of ST's low-power UART, the one that comes with version 4
 * of the USART (brio/st/regs/usart_v4.hpp): the USART's own map with
 * fewer fields - no oversampling choice, no synchronous mode, no
 * smartcard, IrDA, LIN, receiver timeout or auto baud rate - and a
 * divisor of 20 bits in 256ths of a kernel clock, which is what lets it
 * run at 9600 baud from a 32.768 kHz crystal. The STM32G0, the STM32G4
 * and the STM32H5 carry it. The driver (brio/st/lpuart_v4.hpp), the
 * host's model and the bench suite are written against this file, in the
 * words of util/register.hpp.
 *
 * The source is the manual, read in three copies: RM0444 Rev 6 section
 * 34.7 (STM32G0), RM0440 Rev 9 section 41.7 (STM32G4) and RM0481 Rev 5
 * section 57.7 (STM32H5). Section numbers below are RM0444's; RM0440's
 * 41.7.n is 34.7.n, and RM0481 numbers every register after CR3 one
 * higher. The device headers have no struct and no macros of the LPUART's
 * own: they reach it through the USART's, so test/st_registers records
 * there every USART field this block has not.
 *
 * CR1 and ISR (and CR3 in RM0481) are printed twice, once for each state
 * of FIFOEN; they are described once, as the USART's are, with RXFNE
 * under the name RXNE and TXFNF under the name TXE.
 *
 * The locks are the manual's notes: "can only be written when the LPUART
 * is disabled (UE = 0)". The two FIFO thresholds carry the note in RM0481
 * 57.7.4 alone; ADD may be written with RE = 0 too (34.7.3), which one
 * lock cannot say.
 */

#pragma once

#include <stddef.h>

#include "util/register.hpp"

namespace brio {

struct LpuartV4Regs {
    static constexpr Lock disabled{"UE", 0x00, 1u << 0};

    /// Control register 1 (34.7.1, 34.7.2).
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
        static constexpr Field dedt{"DEDT", 16, 5, disabled};     ///< kernel clock cycles
        static constexpr Field deat{"DEAT", 21, 5, disabled};
        static constexpr Field m1{"M1", 28, 1, disabled};
        static constexpr Field fifoen{"FIFOEN", 29, 1, disabled};
        static constexpr Field txfeie{"TXFEIE", 30};
        static constexpr Field rxffie{"RXFFIE", 31};
        static constexpr Field fields[]{ue, uesm, re, te, idleie, rxneie, tcie, txeie, peie, ps, pce, wake, m0, mme, cmie,
                                        dedt, deat, m1, fifoen, txfeie, rxffie};
        static constexpr Register reg{"CR1", 0x00, 0x00000000, fields};
    };

    /// Control register 2 (34.7.3).
    struct Cr2 {
        static constexpr Field addm7{"ADDM7", 4, 1, disabled};
        static constexpr Field stop{"STOP", 12, 2, disabled};     ///< 00 = 1 bit, 10 = 2; the others are reserved
        static constexpr Field swap{"SWAP", 15, 1, disabled};
        static constexpr Field rxinv{"RXINV", 16, 1, disabled};
        static constexpr Field txinv{"TXINV", 17, 1, disabled};
        static constexpr Field datainv{"DATAINV", 18, 1, disabled};
        static constexpr Field msbfirst{"MSBFIRST", 19, 1, disabled};
        static constexpr Field add{"ADD", 24, 8, disabled};
        static constexpr Field fields[]{addm7, stop, swap, rxinv, txinv, datainv, msbfirst, add};
        static constexpr Register reg{"CR2", 0x04, 0x00000000, fields};
    };

    /// Control register 3 (34.7.4).
    struct Cr3 {
        static constexpr Field eie{"EIE", 0};
        static constexpr Field hdsel{"HDSEL", 3, 1, disabled};
        static constexpr Field dmar{"DMAR", 6};
        static constexpr Field dmat{"DMAT", 7};
        static constexpr Field rtse{"RTSE", 8, 1, disabled};
        static constexpr Field ctse{"CTSE", 9, 1, disabled};
        static constexpr Field ctsie{"CTSIE", 10};
        static constexpr Field ovrdis{"OVRDIS", 12, 1, disabled};
        static constexpr Field ddre{"DDRE", 13, 1, disabled};
        static constexpr Field dem{"DEM", 14, 1, disabled};
        static constexpr Field dep{"DEP", 15, 1, disabled};       ///< DE is active 0 = high, 1 = low
        static constexpr Field wus{"WUS", 20, 2, disabled};       ///< 00 = address match, 10 = start bit, 11 = RXNE
        static constexpr Field wufie{"WUFIE", 22};
        static constexpr Field txftie{"TXFTIE", 23};
        static constexpr Field rxftcfg{"RXFTCFG", 25, 3, disabled};   ///< 1/8, 1/4, 1/2, 3/4, 7/8 received, 101 = full
        static constexpr Field rxftie{"RXFTIE", 28};
        static constexpr Field txftcfg{"TXFTCFG", 29, 3, disabled};   ///< the same eighths empty, 101 = all empty
        static constexpr Field fields[]{eie, hdsel, dmar, dmat, rtse, ctse, ctsie, ovrdis, ddre, dem, dep, wus, wufie, txftie,
                                        rxftcfg, rxftie, txftcfg};
        static constexpr Register reg{"CR3", 0x08, 0x00000000, fields};
    };

    /// Baud rate register (34.7.5): 256 x the kernel clock / the baud rate,
    /// never below 0x300.
    struct Brr {
        static constexpr Field brr{"BRR", 0, 20, disabled};
        static constexpr Field fields[]{brr};
        static constexpr Register reg{"BRR", 0x0C, 0x00000000, fields};
    };

    /// Request register (34.7.6).
    struct Rqr {
        static constexpr Field sbkrq{"SBKRQ", 1, 1, Access::w};
        static constexpr Field mmrq{"MMRQ", 2, 1, Access::w};
        static constexpr Field rxfrq{"RXFRQ", 3, 1, Access::w};
        static constexpr Field txfrq{"TXFRQ", 4, 1, Access::w};
        static constexpr Field fields[]{sbkrq, mmrq, rxfrq, txfrq};
        static constexpr Register reg{"RQR", 0x18, 0x00000000, fields};
    };

    /// Interrupt and status register (34.7.7, 34.7.8). The reset value is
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
        static constexpr Field ctsif{"CTSIF", 9, 1, Access::r};
        static constexpr Field cts{"CTS", 10, 1, Access::r};      ///< the pad's level inverted
        static constexpr Field busy{"BUSY", 16, 1, Access::r};
        static constexpr Field cmf{"CMF", 17, 1, Access::r};
        static constexpr Field sbkf{"SBKF", 18, 1, Access::r};
        static constexpr Field rwu{"RWU", 19, 1, Access::r};
        static constexpr Field wuf{"WUF", 20, 1, Access::r};
        static constexpr Field teack{"TEACK", 21, 1, Access::r};
        static constexpr Field reack{"REACK", 22, 1, Access::r};
        static constexpr Field txfe{"TXFE", 23, 1, Access::r};
        static constexpr Field rxff{"RXFF", 24, 1, Access::r};
        static constexpr Field rxft{"RXFT", 26, 1, Access::r};
        static constexpr Field txft{"TXFT", 27, 1, Access::r};
        static constexpr Field fields[]{pe, fe, ne, ore, idle, rxne, tc, txe, ctsif, cts, busy, cmf, sbkf, rwu, wuf, teack,
                                        reack, txfe, rxff, rxft, txft};
        static constexpr Register reg{"ISR", 0x1C, 0x000000C0, fields};
    };

    /// Interrupt flag clear register (34.7.9).
    struct Icr {
        static constexpr Field pecf{"PECF", 0, 1, Access::w};
        static constexpr Field fecf{"FECF", 1, 1, Access::w};
        static constexpr Field necf{"NECF", 2, 1, Access::w};
        static constexpr Field orecf{"ORECF", 3, 1, Access::w};
        static constexpr Field idlecf{"IDLECF", 4, 1, Access::w};
        static constexpr Field tccf{"TCCF", 6, 1, Access::w};
        static constexpr Field ctscf{"CTSCF", 9, 1, Access::w};
        static constexpr Field cmcf{"CMCF", 17, 1, Access::w};
        static constexpr Field wucf{"WUCF", 20, 1, Access::w};
        static constexpr Field fields[]{pecf, fecf, necf, orecf, idlecf, tccf, ctscf, cmcf, wucf};
        static constexpr Register reg{"ICR", 0x20, 0x00000000, fields};
    };

    /// Receive data register (34.7.10): the way out of the receive FIFO.
    /// With the parity on, the top bit of the word is the parity received.
    struct Rdr {
        static constexpr Field rdr{"RDR", 0, 9, Access::r};
        static constexpr Field fields[]{rdr};
        static constexpr Register reg{"RDR", 0x24, 0x00000000, fields};
    };

    /// Transmit data register (34.7.11): the way into the transmit FIFO,
    /// written only while TXE stands.
    struct Tdr {
        static constexpr Field tdr{"TDR", 0, 9, Access::port};
        static constexpr Field fields[]{tdr};
        static constexpr Register reg{"TDR", 0x28, 0x00000000, fields};
    };

    /// Prescaler register (34.7.12): the kernel clock divided by 1, 2, 4,
    /// 6, 8, 10, 12, 16, 32, 64, 128 or 256; above 1011 it divides by 256.
    struct Presc {
        static constexpr Field prescaler{"PRESCALER", 0, 4, disabled};
        static constexpr Field fields[]{prescaler};
        static constexpr Register reg{"PRESC", 0x2C, 0x00000000, fields};
    };

    static constexpr Register registers[]{Cr1::reg, Cr2::reg, Cr3::reg, Brr::reg, Rqr::reg,
                                          Isr::reg, Icr::reg, Rdr::reg, Tdr::reg, Presc::reg};
    static constexpr RegisterBlock block{"lpuart_v4", 0x30, registers};

    /// The block's map: `Word` is a memory-mapped register on a chip and a
    /// model's word on the host.
    template <typename Word>
    struct Block {
        Word CR1;
        Word CR2;
        Word CR3;
        Word BRR;
        Word RESERVED0;    ///< 0x10 and 0x14 hold nothing here
        Word RESERVED1;
        Word RQR;
        Word ISR;
        Word ICR;
        Word RDR;
        Word TDR;
        Word PRESC;
    };
};

static_assert(well_formed(LpuartV4Regs::block));
static_assert(LpuartV4Regs::disabled.mask == LpuartV4Regs::Cr1::ue);
static_assert(offsetof(LpuartV4Regs::Block<MmioWord>, BRR) == LpuartV4Regs::Brr::reg.offset &&
              offsetof(LpuartV4Regs::Block<MmioWord>, ISR) == LpuartV4Regs::Isr::reg.offset &&
              offsetof(LpuartV4Regs::Block<MmioWord>, TDR) == LpuartV4Regs::Tdr::reg.offset &&
              offsetof(LpuartV4Regs::Block<MmioWord>, PRESC) == LpuartV4Regs::Presc::reg.offset &&
              sizeof(LpuartV4Regs::Block<MmioWord>) == LpuartV4Regs::block.size,
              "the map and the description put a register at one offset");

} // namespace brio
