/*
 * fdcan_v1.hpp
 *
 * The registers and the message RAM of ST's FDCAN block, version 1: the
 * FD controller area network with a message RAM of a fixed layout, three
 * elements in each FIFO. The STM32G0, the STM32G4 and the STM32H5 carry
 * it. This file is the description the driver (brio/st/fdcan_v1.hpp), the
 * host's model (brio/host/sim_fdcan_v1.hpp) and the bench suite are
 * written against, in the words of util/register.hpp.
 *
 * The source is the manual, read in three copies: RM0440 Rev 9 chapter 44
 * (STM32G4), RM0444 Rev 6 chapter 36 (STM32G0) and RM0481 chapter 60
 * (STM32H5). They give the same registers, fields and reset values. The
 * section numbers here are RM0440's; 44.x.n is 36.x.n in RM0444 and 60.x.n
 * in RM0481. The device headers and the SVD files of the three families
 * were compared with it field by field (test/st_registers says how, and
 * lists where one of them disagrees and which source is right).
 *
 * THE LOCK. Every configuration field is write-protected: the block takes
 * a write only while CCCR.INIT and CCCR.CCE are both set (44.3.4). That is
 * `configuring`, a lock that opens. The test register has a lock of its
 * own, CCCR.TEST (`testing`).
 *
 * THE MESSAGE RAM (FdcanV1Ram) is ordinary memory of 212 words an
 * instance, where the filters, the received and the transmitted frames and
 * the transmit events live. Nothing configures its layout in this version
 * of the block, so the layout is part of the version and is described
 * here, element by element.
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include "util/register.hpp"

namespace brio {

struct FdcanV1Regs {
    static constexpr Lock configuring{"INIT+CCE", 0x18, 0x3u, true};
    static constexpr Lock testing{"TEST", 0x18, 1u << 7, true};

    /// Core release: the design's version and date.
    struct Crel {   // 44.4.1
        static constexpr Field rel{"REL", 28, 4, Access::r};
        static constexpr Field step{"STEP", 24, 4, Access::r};
        static constexpr Field substep{"SUBSTEP", 20, 4, Access::r};
        static constexpr Field year{"YEAR", 16, 4, Access::r};
        static constexpr Field mon{"MON", 8, 8, Access::r};
        static constexpr Field day{"DAY", 0, 8, Access::r};
        static constexpr Field fields[]{rel, step, substep, year, mon, day};
        static constexpr Register reg{"CREL", 0x00, 0x32141218, fields};
    };

    /// Endianness test value.
    struct Endn {   // 44.4.2
        static constexpr Field etv{"ETV", 0, 32, Access::r};
        static constexpr Field fields[]{etv};
        static constexpr Register reg{"ENDN", 0x04, 0x87654321, fields};
    };

    /// Data bit timing: every number is one less than what it counts.
    struct Dbtp {   // 44.4.3
        static constexpr Field dsjw{"DSJW", 0, 4, configuring};
        static constexpr Field dtseg2{"DTSEG2", 4, 4, configuring};  ///< quanta after the sample point
        static constexpr Field dtseg1{"DTSEG1", 8, 5, configuring};  ///< quanta before it, the first one apart
        static constexpr Field dbrp{"DBRP", 16, 5, configuring};    ///< tq = (DBRP + 1) / fdcan_tq_ck
        static constexpr Field tdc{"TDC", 23, 1, configuring};      ///< transmitter delay compensation
        static constexpr Field fields[]{dsjw, dtseg2, dtseg1, dbrp, tdc};
        static constexpr Register reg{"DBTP", 0x0C, 0x00000A33, fields};
    };

    /// Test register: at its reset value while CCCR.TEST is clear.
    struct Test {   // 44.4.4
        static constexpr Field lbck{"LBCK", 4, 1, testing};         ///< loop-back
        static constexpr Field tx{"TX", 5, 2, testing};             ///< what drives FDCANn_TX
        static constexpr Field rx{"RX", 7, 1, Access::r};           ///< the level of FDCANn_RX, 1 recessive
        static constexpr Field fields[]{lbck, tx, rx};
        static constexpr Register reg{"TEST", 0x10, 0x00000000, fields};
    };

    /// Message RAM watchdog.
    struct Rwd {   // 44.4.5
        static constexpr Field wdc{"WDC", 0, 8, configuring};       ///< the start value; 0 is off
        static constexpr Field wdv{"WDV", 8, 8, Access::r};
        static constexpr Field fields[]{wdc, wdv};
        static constexpr Register reg{"RWD", 0x14, 0x00000000, fields};
    };

    /// Control. TEST, MON and ASM are set only with INIT and CCE set and
    /// cleared at any time; CCE moves only with INIT set, and falls with it.
    /// Neither rule is a field's lock, so they are said here.
    struct Cccr {   // 44.4.6
        static constexpr Field init{"INIT", 0};
        static constexpr Field cce{"CCE", 1};
        static constexpr Field asm_{"ASM", 2};                      ///< restricted operation; the block sets it too
        static constexpr Field csa{"CSA", 3, 1, Access::r};         ///< clock stop acknowledged
        static constexpr Field csr{"CSR", 4};                       ///< clock stop requested
        static constexpr Field mon{"MON", 5};                       ///< bus monitoring
        static constexpr Field dar{"DAR", 6, 1, configuring};       ///< no automatic retransmission
        static constexpr Field test{"TEST", 7};                     ///< opens the test register
        static constexpr Field fdoe{"FDOE", 8, 1, configuring};     ///< FD operation
        static constexpr Field brse{"BRSE", 9, 1, configuring};     ///< bit rate switching
        static constexpr Field pxhd{"PXHD", 12, 1, configuring};    ///< protocol exception handling off
        static constexpr Field efbi{"EFBI", 13, 1, configuring};    ///< edge filtering while integrating
        static constexpr Field txp{"TXP", 14, 1, configuring};      ///< transmit pause
        static constexpr Field niso{"NISO", 15, 1, configuring};    ///< the Bosch V1.0 frame, not ISO 11898-1's
        static constexpr Field fields[]{init, cce, asm_, csa, csr, mon, dar, test, fdoe, brse, pxhd, efbi, txp,
                                        niso};
        static constexpr Register reg{"CCCR", 0x18, 0x00000001, fields};
    };

    /// Nominal bit timing: every number is one less than what it counts.
    struct Nbtp {   // 44.4.7
        static constexpr Field ntseg2{"NTSEG2", 0, 7, configuring};
        static constexpr Field ntseg1{"NTSEG1", 8, 8, configuring};
        static constexpr Field nbrp{"NBRP", 16, 9, configuring};    ///< tq = (NBRP + 1) / fdcan_tq_ck
        static constexpr Field nsjw{"NSJW", 25, 7, configuring};
        static constexpr Field fields[]{ntseg2, ntseg1, nbrp, nsjw};
        static constexpr Register reg{"NBTP", 0x1C, 0x06000A03, fields};
    };

    /// Timestamp counter: its source and its unit of 1 to 16 bit times.
    struct Tscc {   // 44.4.8
        static constexpr Field tss{"TSS", 0, 2, configuring};
        static constexpr Field tcp{"TCP", 16, 4, configuring};
        static constexpr Field fields[]{tss, tcp};
        static constexpr Register reg{"TSCC", 0x20, 0x00000000, fields};
    };

    /// The timestamp counter. Writing anything clears the internal one.
    struct Tscv {   // 44.4.9
        static constexpr Field tsc{"TSC", 0, 16, Access::port};
        static constexpr Field fields[]{tsc};
        static constexpr Register reg{"TSCV", 0x24, 0x00000000, fields};
    };

    /// Timeout counter: on or off, what starts it, its period.
    struct Tocc {   // 44.4.10
        static constexpr Field etoc{"ETOC", 0, 1, configuring};
        static constexpr Field tos{"TOS", 1, 2, configuring};
        static constexpr Field top{"TOP", 16, 16, configuring};
        static constexpr Field fields[]{etoc, tos, top};
        static constexpr Register reg{"TOCC", 0x28, 0xFFFF0000, fields};
    };

    /// The timeout counter. Writing anything in continuous mode presets it.
    struct Tocv {   // 44.4.11
        static constexpr Field toc{"TOC", 0, 16, Access::port};
        static constexpr Field fields[]{toc};
        static constexpr Register reg{"TOCV", 0x2C, 0x0000FFFF, fields};
    };

    /// Error counters. Reading the register clears CEL.
    struct Ecr {   // 44.4.12
        static constexpr Field tec{"TEC", 0, 8, Access::r};
        static constexpr Field rec{"REC", 8, 7, Access::r};
        static constexpr Field rp{"RP", 15, 1, Access::r};          ///< the receive counter is at 128
        static constexpr Field cel{"CEL", 16, 8, Access::r};        ///< errors counted since the last read
        static constexpr Field fields[]{tec, rec, rp, cel};
        static constexpr Register reg{"ECR", 0x40, 0x00000000, fields};
    };

    /// Protocol status. Reading the register sets LEC and DLEC to 7 and
    /// clears RESI, RBRS, REDL and PXE.
    struct Psr {   // 44.4.13
        static constexpr Field lec{"LEC", 0, 3, Access::r};         ///< last error, nominal phase
        static constexpr Field act{"ACT", 3, 2, Access::r};         ///< 0 synchronizing, 1 idle, 2 receiver, 3 transmitter
        static constexpr Field ep{"EP", 5, 1, Access::r};           ///< error passive
        static constexpr Field ew{"EW", 6, 1, Access::r};           ///< a counter at 96
        static constexpr Field bo{"BO", 7, 1, Access::r};           ///< bus off
        static constexpr Field dlec{"DLEC", 8, 3, Access::r};       ///< last error, data phase
        static constexpr Field resi{"RESI", 11, 1, Access::r};
        static constexpr Field rbrs{"RBRS", 12, 1, Access::r};
        static constexpr Field redl{"REDL", 13, 1, Access::r};
        static constexpr Field pxe{"PXE", 14, 1, Access::r};        ///< protocol exception
        static constexpr Field tdcv{"TDCV", 16, 7, Access::r};      ///< the secondary sample point, in mtq
        static constexpr Field fields[]{lec, act, ep, ew, bo, dlec, resi, rbrs, redl, pxe, tdcv};
        static constexpr Register reg{"PSR", 0x44, 0x00000707, fields};
    };

    /// Transmitter delay compensation: the offset and the filter window.
    struct Tdcr {   // 44.4.14
        static constexpr Field tdcf{"TDCF", 0, 7, configuring};
        static constexpr Field tdco{"TDCO", 8, 7, configuring};
        static constexpr Field fields[]{tdcf, tdco};
        static constexpr Register reg{"TDCR", 0x48, 0x00000000, fields};
    };

    /// Interrupt flags, each set by an edge and cleared by writing 1.
    struct Ir {   // 44.4.15
        static constexpr Field rf0n{"RF0N", 0, 1, Access::rc_w1};   ///< a message went into receive FIFO 0
        static constexpr Field rf0f{"RF0F", 1, 1, Access::rc_w1};   ///< receive FIFO 0 full
        static constexpr Field rf0l{"RF0L", 2, 1, Access::rc_w1};   ///< a message for receive FIFO 0 was lost
        static constexpr Field rf1n{"RF1N", 3, 1, Access::rc_w1};   ///< the same three for receive FIFO 1
        static constexpr Field rf1f{"RF1F", 4, 1, Access::rc_w1};
        static constexpr Field rf1l{"RF1L", 5, 1, Access::rc_w1};
        static constexpr Field hpm{"HPM", 6, 1, Access::rc_w1};     ///< a filter with the priority action matched
        static constexpr Field tc{"TC", 7, 1, Access::rc_w1};       ///< a buffer TXBTIE names was sent
        static constexpr Field tcf{"TCF", 8, 1, Access::rc_w1};     ///< a buffer TXBCIE names was cancelled
        static constexpr Field tfe{"TFE", 9, 1, Access::rc_w1};     ///< the transmit FIFO is empty
        static constexpr Field tefn{"TEFN", 10, 1, Access::rc_w1};  ///< an element went into the transmit event FIFO
        static constexpr Field teff{"TEFF", 11, 1, Access::rc_w1};  ///< that FIFO is full
        static constexpr Field tefl{"TEFL", 12, 1, Access::rc_w1};  ///< an element for it was lost
        static constexpr Field tsw{"TSW", 13, 1, Access::rc_w1};    ///< the timestamp counter wrapped
        static constexpr Field mraf{"MRAF", 14, 1, Access::rc_w1};  ///< the message RAM did not answer in time
        static constexpr Field too{"TOO", 15, 1, Access::rc_w1};    ///< the timeout counter reached zero
        static constexpr Field elo{"ELO", 16, 1, Access::rc_w1};    ///< ECR.CEL overflowed
        static constexpr Field ep{"EP", 17, 1, Access::rc_w1};      ///< PSR.EP changed
        static constexpr Field ew{"EW", 18, 1, Access::rc_w1};      ///< PSR.EW changed
        static constexpr Field bo{"BO", 19, 1, Access::rc_w1};      ///< PSR.BO changed
        static constexpr Field wdi{"WDI", 20, 1, Access::rc_w1};    ///< the message RAM watchdog ran out
        static constexpr Field pea{"PEA", 21, 1, Access::rc_w1};    ///< a protocol error at the nominal bit rate
        static constexpr Field ped{"PED", 22, 1, Access::rc_w1};    ///< a protocol error at the data bit rate
        static constexpr Field ara{"ARA", 23, 1, Access::rc_w1};    ///< a reserved address was accessed
        static constexpr Field fields[]{rf0n, rf0f, rf0l, rf1n, rf1f, rf1l, hpm, tc, tcf, tfe, tefn, teff,
                                        tefl, tsw, mraf, too, elo, ep, ew, bo, wdi, pea, ped, ara};
        static constexpr Register reg{"IR", 0x50, 0x00000000, fields};
    };

    /// Interrupt enables, one a flag at the flag's position.
    struct Ie {   // 44.4.16
        static constexpr Field rf0ne{"RF0NE", 0};
        static constexpr Field rf0fe{"RF0FE", 1};
        static constexpr Field rf0le{"RF0LE", 2};
        static constexpr Field rf1ne{"RF1NE", 3};
        static constexpr Field rf1fe{"RF1FE", 4};
        static constexpr Field rf1le{"RF1LE", 5};
        static constexpr Field hpme{"HPME", 6};
        static constexpr Field tce{"TCE", 7};
        static constexpr Field tcfe{"TCFE", 8};
        static constexpr Field tfee{"TFEE", 9};
        static constexpr Field tefne{"TEFNE", 10};
        static constexpr Field teffe{"TEFFE", 11};
        static constexpr Field tefle{"TEFLE", 12};
        static constexpr Field tswe{"TSWE", 13};
        static constexpr Field mrafe{"MRAFE", 14};
        static constexpr Field tooe{"TOOE", 15};
        static constexpr Field eloe{"ELOE", 16};
        static constexpr Field epe{"EPE", 17};
        static constexpr Field ewe{"EWE", 18};
        static constexpr Field boe{"BOE", 19};
        static constexpr Field wdie{"WDIE", 20};
        static constexpr Field peae{"PEAE", 21};
        static constexpr Field pede{"PEDE", 22};
        static constexpr Field arae{"ARAE", 23};
        static constexpr Field fields[]{rf0ne, rf0fe, rf0le, rf1ne, rf1fe, rf1le, hpme, tce, tcfe, tfee, tefne,
                                        teffe, tefle, tswe, mrafe, tooe, eloe, epe, ewe, boe, wdie, peae, pede,
                                        arae};
        static constexpr Register reg{"IE", 0x54, 0x00000000, fields};
    };

    /// Line select: seven groups of flags, a set bit sends its group to
    /// line 1.
    struct Ils {   // 44.4.17
        static constexpr Field rxfifo0{"RXFIFO0", 0};               ///< RF0N RF0F RF0L
        static constexpr Field rxfifo1{"RXFIFO1", 1};               ///< RF1N RF1F RF1L
        static constexpr Field smsg{"SMSG", 2};                     ///< HPM TC TCF
        static constexpr Field tferr{"TFERR", 3};                   ///< TFE TEFN TEFF TEFL
        static constexpr Field misc{"MISC", 4};                     ///< TSW MRAF TOO
        static constexpr Field berr{"BERR", 5};                     ///< ELO EP
        static constexpr Field perr{"PERR", 6};                     ///< EW BO WDI PEA PED ARA
        static constexpr Field fields[]{rxfifo0, rxfifo1, smsg, tferr, misc, berr, perr};
        static constexpr Register reg{"ILS", 0x58, 0x00000000, fields};
    };

    /// The two lines, enabled one by one.
    struct Ile {   // 44.4.18
        static constexpr Field eint0{"EINT0", 0};
        static constexpr Field eint1{"EINT1", 1};
        static constexpr Field fields[]{eint0, eint1};
        static constexpr Register reg{"ILE", 0x5C, 0x00000000, fields};
    };

    /// Global filter configuration.
    struct Rxgfc {   // 44.4.19
        static constexpr Field rrfe{"RRFE", 0, 1, configuring};     ///< reject remote frames, extended
        static constexpr Field rrfs{"RRFS", 1, 1, configuring};     ///< and standard
        static constexpr Field anfe{"ANFE", 2, 2, configuring};     ///< frames no filter matched, extended
        static constexpr Field anfs{"ANFS", 4, 2, configuring};     ///< and standard
        static constexpr Field f1om{"F1OM", 8, 1, configuring};     ///< FIFO 1 overwrites when full
        static constexpr Field f0om{"F0OM", 9, 1, configuring};     ///< and FIFO 0
        static constexpr Field lss{"LSS", 16, 5, configuring};      ///< standard filters in use
        static constexpr Field lse{"LSE", 24, 4, configuring};      ///< extended filters in use
        static constexpr Field fields[]{rrfe, rrfs, anfe, anfs, f1om, f0om, lss, lse};
        static constexpr Register reg{"RXGFC", 0x80, 0x00000000, fields};
    };

    /// The mask ANDed with every extended identifier before the filters.
    struct Xidam {   // 44.4.20
        static constexpr Field eidm{"EIDM", 0, 29, configuring};
        static constexpr Field fields[]{eidm};
        static constexpr Register reg{"XIDAM", 0x84, 0x1FFFFFFF, fields};
    };

    /// The last priority match: which filter, where the frame went.
    struct Hpms {   // 44.4.21
        static constexpr Field bidx{"BIDX", 0, 3, Access::r};
        static constexpr Field msi{"MSI", 6, 2, Access::r};
        static constexpr Field fidx{"FIDX", 8, 5, Access::r};
        static constexpr Field flst{"FLST", 15, 1, Access::r};
        static constexpr Field fields[]{bidx, msi, fidx, flst};
        static constexpr Register reg{"HPMS", 0x88, 0x00000000, fields};
    };

    /// Receive FIFO 0 status.
    struct Rxf0s {   // 44.4.22
        static constexpr Field f0fl{"F0FL", 0, 4, Access::r};       ///< fill level
        static constexpr Field f0gi{"F0GI", 8, 2, Access::r};       ///< get index
        static constexpr Field f0pi{"F0PI", 16, 2, Access::r};      ///< put index
        static constexpr Field f0f{"F0F", 24, 1, Access::r};        ///< full
        static constexpr Field rf0l{"RF0L", 25, 1, Access::r};      ///< IR.RF0L again
        static constexpr Field fields[]{f0fl, f0gi, f0pi, f0f, rf0l};
        static constexpr Register reg{"RXF0S", 0x90, 0x00000000, fields};
    };

    /// Receive FIFO 0 acknowledge: the last element read.
    struct Rxf0a {   // 44.4.23
        static constexpr Field f0ai{"F0AI", 0, 3};
        static constexpr Field fields[]{f0ai};
        static constexpr Register reg{"RXF0A", 0x94, 0x00000000, fields};
    };

    /// Receive FIFO 1 status.
    struct Rxf1s {   // 44.4.24
        static constexpr Field f1fl{"F1FL", 0, 4, Access::r};       ///< fill level
        static constexpr Field f1gi{"F1GI", 8, 2, Access::r};       ///< get index
        static constexpr Field f1pi{"F1PI", 16, 2, Access::r};      ///< put index
        static constexpr Field f1f{"F1F", 24, 1, Access::r};        ///< full
        static constexpr Field rf1l{"RF1L", 25, 1, Access::r};      ///< IR.RF1L again
        static constexpr Field fields[]{f1fl, f1gi, f1pi, f1f, rf1l};
        static constexpr Register reg{"RXF1S", 0x98, 0x00000000, fields};
    };

    /// Receive FIFO 1 acknowledge: the last element read.
    struct Rxf1a {   // 44.4.25
        static constexpr Field f1ai{"F1AI", 0, 3};
        static constexpr Field fields[]{f1ai};
        static constexpr Register reg{"RXF1A", 0x9C, 0x00000000, fields};
    };

    /// Transmit buffers: a FIFO, or a queue.
    struct Txbc {   // 44.4.26
        static constexpr Field tfqm{"TFQM", 24, 1, configuring};
        static constexpr Field fields[]{tfqm};
        static constexpr Register reg{"TXBC", 0xC0, 0x00000000, fields};
    };

    /// Transmit FIFO or queue status. TFFL and TFGI read zero for a queue.
    struct Txfqs {   // 44.4.27
        static constexpr Field tffl{"TFFL", 0, 3, Access::r};       ///< free buffers
        static constexpr Field tfgi{"TFGI", 8, 2, Access::r};
        static constexpr Field tfqpi{"TFQPI", 16, 2, Access::r};    ///< put index
        static constexpr Field tfqf{"TFQF", 21, 1, Access::r};      ///< full
        static constexpr Field fields[]{tffl, tfgi, tfqpi, tfqf};
        static constexpr Register reg{"TXFQS", 0xC4, 0x00000003, fields};
    };

    /// Requests pending, a bit a buffer in this register and the next six.
    struct Txbrp {   // 44.4.28
        static constexpr Field trp{"TRP", 0, 3, Access::r};
        static constexpr Field fields[]{trp};
        static constexpr Register reg{"TXBRP", 0xC8, 0x00000000, fields};
    };

    /// Requests to add. Written only with CCE clear (44.3.4).
    struct Txbar {   // 44.4.29
        static constexpr Field ar{"AR", 0, 3, Access::rs};
        static constexpr Field fields[]{ar};
        static constexpr Register reg{"TXBAR", 0xCC, 0x00000000, fields};
    };

    /// Requests to cancel. Written only with CCE clear (44.3.4).
    struct Txbcr {   // 44.4.30
        static constexpr Field cr{"CR", 0, 3, Access::rs};
        static constexpr Field fields[]{cr};
        static constexpr Register reg{"TXBCR", 0xD0, 0x00000000, fields};
    };

    /// Transmissions that occurred.
    struct Txbto {   // 44.4.31
        static constexpr Field to{"TO", 0, 3, Access::r};
        static constexpr Field fields[]{to};
        static constexpr Register reg{"TXBTO", 0xD4, 0x00000000, fields};
    };

    /// Cancellations that finished.
    struct Txbcf {   // 44.4.32
        static constexpr Field cf{"CF", 0, 3, Access::r};
        static constexpr Field fields[]{cf};
        static constexpr Register reg{"TXBCF", 0xD8, 0x00000000, fields};
    };

    /// Which buffers raise IR.TC.
    struct Txbtie {   // 44.4.33
        static constexpr Field tie{"TIE", 0, 3};
        static constexpr Field fields[]{tie};
        static constexpr Register reg{"TXBTIE", 0xDC, 0x00000000, fields};
    };

    /// Which buffers raise IR.TCF.
    struct Txbcie {   // 44.4.34
        static constexpr Field cfie{"CFIE", 0, 3};
        static constexpr Field fields[]{cfie};
        static constexpr Register reg{"TXBCIE", 0xE0, 0x00000000, fields};
    };

    /// Transmit event FIFO status.
    struct Txefs {   // 44.4.35
        static constexpr Field effl{"EFFL", 0, 3, Access::r};       ///< fill level
        static constexpr Field efgi{"EFGI", 8, 2, Access::r};       ///< get index
        static constexpr Field efpi{"EFPI", 16, 2, Access::r};      ///< put index
        static constexpr Field eff{"EFF", 24, 1, Access::r};        ///< full
        static constexpr Field tefl{"TEFL", 25, 1, Access::r};      ///< IR.TEFL again
        static constexpr Field fields[]{effl, efgi, efpi, eff, tefl};
        static constexpr Register reg{"TXEFS", 0xE4, 0x00000000, fields};
    };

    /// Transmit event FIFO acknowledge: the last element read.
    struct Txefa {   // 44.4.36
        static constexpr Field efai{"EFAI", 0, 2};
        static constexpr Field fields[]{efai};
        static constexpr Register reg{"TXEFA", 0xE8, 0x00000000, fields};
    };

    /// The kernel clock's divider for every instance of the chip. Only the
    /// first instance has the register, and that instance's INIT and CCE open
    /// it.
    struct Ckdiv {   // 44.4.37
        static constexpr Field pdiv{"PDIV", 0, 4, configuring};     ///< 0: 1, else twice the code
        static constexpr Field fields[]{pdiv};
        static constexpr Register reg{"CKDIV", 0x100, 0x00000000, fields};
    };

    static constexpr Register registers[]{Crel::reg, Endn::reg, Dbtp::reg, Test::reg, Rwd::reg, Cccr::reg,
                                          Nbtp::reg, Tscc::reg, Tscv::reg, Tocc::reg, Tocv::reg, Ecr::reg,
                                          Psr::reg, Tdcr::reg, Ir::reg, Ie::reg, Ils::reg, Ile::reg,
                                          Rxgfc::reg, Xidam::reg, Hpms::reg, Rxf0s::reg, Rxf0a::reg,
                                          Rxf1s::reg, Rxf1a::reg, Txbc::reg, Txfqs::reg, Txbrp::reg,
                                          Txbar::reg, Txbcr::reg, Txbto::reg, Txbcf::reg, Txbtie::reg,
                                          Txbcie::reg, Txefs::reg, Txefa::reg, Ckdiv::reg};
    static constexpr RegisterBlock block{"fdcan_v1", 0x104, registers};

    /// The block's map: `Word` is a memory-mapped register on a chip and a
    /// model's word on the host. CKDIV answers at the first instance alone.
    template <typename Word>
    struct Block {
        Word CREL;
        Word ENDN;
        [[maybe_unused]] Word reserved0[1];
        Word DBTP;
        Word TEST;
        Word RWD;
        Word CCCR;
        Word NBTP;
        Word TSCC;
        Word TSCV;
        Word TOCC;
        Word TOCV;
        [[maybe_unused]] Word reserved1[4];
        Word ECR;
        Word PSR;
        Word TDCR;
        [[maybe_unused]] Word reserved2[1];
        Word IR;
        Word IE;
        Word ILS;
        Word ILE;
        [[maybe_unused]] Word reserved3[8];
        Word RXGFC;
        Word XIDAM;
        Word HPMS;
        [[maybe_unused]] Word reserved4[1];
        Word RXF0S;
        Word RXF0A;
        Word RXF1S;
        Word RXF1A;
        [[maybe_unused]] Word reserved5[8];
        Word TXBC;
        Word TXFQS;
        Word TXBRP;
        Word TXBAR;
        Word TXBCR;
        Word TXBTO;
        Word TXBCF;
        Word TXBTIE;
        Word TXBCIE;
        Word TXEFS;
        Word TXEFA;
        [[maybe_unused]] Word reserved6[5];
        Word CKDIV;
    };
};

static_assert(well_formed(FdcanV1Regs::block));
static_assert(FdcanV1Regs::configuring.mask == (FdcanV1Regs::Cccr::init | FdcanV1Regs::Cccr::cce) &&
              FdcanV1Regs::configuring.offset == FdcanV1Regs::Cccr::reg.offset &&
              FdcanV1Regs::testing.mask == FdcanV1Regs::Cccr::test &&
              FdcanV1Regs::testing.offset == FdcanV1Regs::Cccr::reg.offset);
static_assert(offsetof(FdcanV1Regs::Block<MmioWord>, CCCR) == FdcanV1Regs::Cccr::reg.offset &&
              offsetof(FdcanV1Regs::Block<MmioWord>, ECR) == FdcanV1Regs::Ecr::reg.offset &&
              offsetof(FdcanV1Regs::Block<MmioWord>, IR) == FdcanV1Regs::Ir::reg.offset &&
              offsetof(FdcanV1Regs::Block<MmioWord>, RXGFC) == FdcanV1Regs::Rxgfc::reg.offset &&
              offsetof(FdcanV1Regs::Block<MmioWord>, RXF0S) == FdcanV1Regs::Rxf0s::reg.offset &&
              offsetof(FdcanV1Regs::Block<MmioWord>, TXBC) == FdcanV1Regs::Txbc::reg.offset &&
              offsetof(FdcanV1Regs::Block<MmioWord>, TXEFA) == FdcanV1Regs::Txefa::reg.offset &&
              offsetof(FdcanV1Regs::Block<MmioWord>, CKDIV) == FdcanV1Regs::Ckdiv::reg.offset &&
              sizeof(FdcanV1Regs::Block<MmioWord>) == FdcanV1Regs::block.size,
              "the map and the description put a register at one offset");

/// One instance's slice of the message RAM (44.3.6): what sits where, and
/// the words of each element. Its content after a reset is undefined.
struct FdcanV1Ram {
    static constexpr uint16_t words = 212;
    static constexpr uint16_t bytes = words * 4u;            ///< and so the distance between two instances' slices
    static constexpr uint8_t standard_filters = 28;
    static constexpr uint8_t extended_filters = 8;
    static constexpr uint8_t depth = 3;                      ///< elements in each FIFO, and transmit buffers
    static constexpr uint8_t element_words = 18;             ///< a frame: two headers and 64 bytes
    static constexpr uint8_t event_words = 2;
    static constexpr uint8_t extended_filter_words = 2;

    // The sections, as word offsets.
    static constexpr uint16_t flssa = 0x000 / 4;             ///< the standard filters
    static constexpr uint16_t flesa = 0x070 / 4;             ///< the extended filters
    static constexpr uint16_t f0sa = 0x0B0 / 4;              ///< receive FIFO 0
    static constexpr uint16_t f1sa = 0x188 / 4;              ///< receive FIFO 1
    static constexpr uint16_t efsa = 0x260 / 4;              ///< the transmit event FIFO
    static constexpr uint16_t tbsa = 0x278 / 4;              ///< the transmit buffers

    /// The first word of a frame, received (R0, 44.3.8), to send (T0,
    /// 44.3.9) or reported in an event (E0, 44.3.10).
    struct Head {
        static constexpr Field id{"ID", 0, 29};                     ///< an extended identifier
        static constexpr Field standard_id{"ID[28:18]", 18, 11};    ///< a standard one, at the top of the same bits
        static constexpr Field rtr{"RTR", 29};
        static constexpr Field xtd{"XTD", 30};
        static constexpr Field esi{"ESI", 31};
    };
    /// The second word: the length and format every one of the three has...
    struct Format {
        static constexpr Field dlc{"DLC", 16, 4};
        static constexpr Field brs{"BRS", 20};
        static constexpr Field fdf{"FDF", 21};                      ///< EDL in the event element
    };
    /// ... what a received frame adds (R1)...
    struct Received {
        static constexpr Field rxts{"RXTS", 0, 16};
        static constexpr Field fidx{"FIDX", 24, 7};
        static constexpr Field anmf{"ANMF", 31};
    };
    /// ... what a frame to send adds (T1)...
    struct ToSend {
        static constexpr Field efc{"EFC", 23};
        static constexpr Field mm{"MM", 24, 8};
    };
    /// ... and what an event adds (E1).
    struct Event {
        static constexpr Field txts{"TXTS", 0, 16};
        static constexpr Field et{"ET", 22, 2};
        static constexpr Field mm{"MM", 24, 8};
    };
    /// A standard filter, one word (S0, 44.3.11).
    struct Standard {
        static constexpr Field sfid2{"SFID2", 0, 11};
        static constexpr Field sfid1{"SFID1", 16, 11};
        static constexpr Field sfec{"SFEC", 27, 3};
        static constexpr Field sft{"SFT", 30, 2};
    };
    /// An extended filter, two (F0 and F1, 44.3.12).
    struct Extended {
        static constexpr Field efid1{"EFID1", 0, 29};               ///< F0
        static constexpr Field efec{"EFEC", 29, 3};
        static constexpr Field efid2{"EFID2", 0, 29};               ///< F1
        static constexpr Field eft{"EFT", 30, 2};
    };
};

static_assert(FdcanV1Ram::flesa == FdcanV1Ram::flssa + FdcanV1Ram::standard_filters &&
              FdcanV1Ram::f0sa == FdcanV1Ram::flesa + FdcanV1Ram::extended_filters * FdcanV1Ram::extended_filter_words &&
              FdcanV1Ram::f1sa == FdcanV1Ram::f0sa + FdcanV1Ram::depth * FdcanV1Ram::element_words &&
              FdcanV1Ram::efsa == FdcanV1Ram::f1sa + FdcanV1Ram::depth * FdcanV1Ram::element_words &&
              FdcanV1Ram::tbsa == FdcanV1Ram::efsa + FdcanV1Ram::depth * FdcanV1Ram::event_words &&
              FdcanV1Ram::words == FdcanV1Ram::tbsa + FdcanV1Ram::depth * FdcanV1Ram::element_words &&
              FdcanV1Ram::bytes == 0x350,
              "the sections the manual places follow one another with no gap");

} // namespace brio
