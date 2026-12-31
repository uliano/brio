/*
 * bxcan.hpp
 *
 * The registers of the bxCAN, the "basic extended CAN" controller: classic
 * CAN 2.0A and B, three transmit mailboxes, two receive FIFOs three frames
 * deep and a table of filters in front of them. The STM32F4 parts with CAN
 * carry it, and so do older parts of ST's and of other makers. This file is
 * the description the driver (brio/st/bxcan.hpp), the host's model
 * (brio/host/sim_bxcan.hpp) and the bench suite are written against, in the
 * words of util/register.hpp.
 *
 * The source is the manual, RM0090 Rev 22 section 32.9 (STM32F42x, F40x),
 * read beside its copy in RM0390 Rev 6 section 30.9 (STM32F446). Section
 * numbers below are RM0090's. The device headers and the SVD files of the
 * family were compared with it field by field (test/st_registers says how,
 * and lists where one of them disagrees and which source is right).
 *
 * Two instances can share one table of filters: the registers from FMR on
 * are then the first one's alone, and the second reads nothing there
 * (32.9.5). The block is described with the 28 banks such a pair has; an
 * instance by itself has 14 (32.3.4), and the bits of the others are
 * reserved.
 *
 * What keeps a field shut, and where that is written:
 *  - BTR opens in initialization mode, which MSR.INAK acknowledges (32.9.2);
 *  - the shape of the banks (FM1R, FS1R, FFA1R) opens while FMR.FINIT
 *    stands (32.9.4);
 *  - a bank's two values open while the bank is inactive or FINIT stands
 *    (32.9.4), and a transmit mailbox while its TME stands (32.9.3). Each
 *    of these is one bit a copy, which a Lock cannot say: the model knows
 *    them, and the driver keeps to them.
 * The registers are reached by words only (32.9).
 */

#pragma once

#include <stddef.h>

#include "util/register.hpp"

namespace brio {

struct BxcanRegs {
    static constexpr uint8_t mailboxes = 3;
    static constexpr uint8_t fifos = 2;
    /// Frames a receive FIFO holds.
    static constexpr uint8_t fifo_depth = 3;
    /// The banks two instances share.
    static constexpr uint8_t banks_most = 28;
    static constexpr uint32_t bank_mask = (1uL << banks_most) - 1u;
    /// The mailboxes' groups in TSR: eight bits each, mailbox 0's lowest.
    static constexpr uint8_t mailbox_flags_each = 8;

    static constexpr Repeat per_mailbox{mailboxes, 0x10, 0};
    static constexpr Repeat per_fifo{fifos, 0x10, 0};
    static constexpr Repeat per_bank{banks_most, 0x08, 0};

    static constexpr Lock initialization{"INAK", 0x04, 1u << 0, true};
    static constexpr Lock filter_initialization{"FINIT", 0x200, 1u << 0, true};

    // ---- control and status (32.9.2) ----------------------------------------------

    /// Master control register.
    struct Mcr {
        static constexpr Field inrq{"INRQ", 0};       ///< ask for initialization mode; cleared, ask to leave it
        static constexpr Field sleep{"SLEEP", 1};     ///< ask for sleep mode; the hardware clears it too, with AWUM
        static constexpr Field txfp{"TXFP", 2};       ///< mailboxes in the order of the requests, not of the identifiers
        static constexpr Field rflm{"RFLM", 3};       ///< a full FIFO drops the new frame, not the last one stored
        static constexpr Field nart{"NART", 4};       ///< one attempt a frame
        static constexpr Field awum{"AWUM", 5};       ///< a frame on the bus ends sleep mode
        static constexpr Field abom{"ABOM", 6};       ///< bus-off ends by itself
        static constexpr Field ttcm{"TTCM", 7};       ///< time-triggered mode
        static constexpr Field reset{"RESET", 15, 1, Access::rs};
        static constexpr Field dbf{"DBF", 16};        ///< stands still while a debugger holds the core
        static constexpr Field fields[]{inrq, sleep, txfp, rflm, nart, awum, abom, ttcm, reset, dbf};
        static constexpr Register reg{"MCR", 0x000, 0x0001'0002, fields};
    };

    /// Master status register.
    struct Msr {
        static constexpr Field inak{"INAK", 0, 1, Access::r};
        static constexpr Field slak{"SLAK", 1, 1, Access::r};
        static constexpr Field erri{"ERRI", 2, 1, Access::rc_w1};
        static constexpr Field wkui{"WKUI", 3, 1, Access::rc_w1};
        static constexpr Field slaki{"SLAKI", 4, 1, Access::rc_w1};
        static constexpr Field txm{"TXM", 8, 1, Access::r};      ///< transmitting
        static constexpr Field rxm{"RXM", 9, 1, Access::r};      ///< receiving
        static constexpr Field samp{"SAMP", 10, 1, Access::r};   ///< the last sample
        static constexpr Field rx{"RX", 11, 1, Access::r};       ///< the receive pad
        static constexpr Field fields[]{inak, slak, erri, wkui, slaki, txm, rxm, samp, rx};
        static constexpr Register reg{"MSR", 0x004, 0x0000'0C02, fields};
    };

    /// Transmit status register. A driver names mailbox 0's group and
    /// shifts by mailbox_flags_each a mailbox.
    struct Tsr {
        static constexpr Field rqcp0{"RQCP0", 0, 1, Access::rc_w1};   ///< the request has ended, one way or another
        static constexpr Field txok0{"TXOK0", 1, 1, Access::rc_w1};
        static constexpr Field alst0{"ALST0", 2, 1, Access::rc_w1};
        static constexpr Field terr0{"TERR0", 3, 1, Access::rc_w1};
        static constexpr Field abrq0{"ABRQ0", 7, 1, Access::rs};
        static constexpr Field rqcp1{"RQCP1", 8, 1, Access::rc_w1};
        static constexpr Field txok1{"TXOK1", 9, 1, Access::rc_w1};
        static constexpr Field alst1{"ALST1", 10, 1, Access::rc_w1};
        static constexpr Field terr1{"TERR1", 11, 1, Access::rc_w1};
        static constexpr Field abrq1{"ABRQ1", 15, 1, Access::rs};
        static constexpr Field rqcp2{"RQCP2", 16, 1, Access::rc_w1};
        static constexpr Field txok2{"TXOK2", 17, 1, Access::rc_w1};
        static constexpr Field alst2{"ALST2", 18, 1, Access::rc_w1};
        static constexpr Field terr2{"TERR2", 19, 1, Access::rc_w1};
        static constexpr Field abrq2{"ABRQ2", 23, 1, Access::rs};
        static constexpr Field code{"CODE", 24, 2, Access::r};        ///< the next mailbox free, or the last to go
        static constexpr Field tme0{"TME0", 26, 1, Access::r};        ///< mailbox 0 is empty
        static constexpr Field tme1{"TME1", 27, 1, Access::r};
        static constexpr Field tme2{"TME2", 28, 1, Access::r};
        static constexpr Field low0{"LOW0", 29, 1, Access::r};        ///< of several pending, mailbox 0 goes last
        static constexpr Field low1{"LOW1", 30, 1, Access::r};
        static constexpr Field low2{"LOW2", 31, 1, Access::r};
        static constexpr Field fields[]{rqcp0, txok0, alst0, terr0, abrq0, rqcp1, txok1, alst1, terr1, abrq1, rqcp2,
                                        txok2, alst2, terr2, abrq2, code,  tme0,  tme1,  tme2,  low0,  low1,  low2};
        static constexpr Register reg{"TSR", 0x008, 0x1C00'0000, fields};
    };

    /// Receive FIFO registers, one a FIFO.
    struct Rfr {
        static constexpr Field fmp{"FMP", 0, 2, Access::r};         ///< frames waiting
        static constexpr Field full{"FULL", 3, 1, Access::rc_w1};
        static constexpr Field fovr{"FOVR", 4, 1, Access::rc_w1};
        static constexpr Field rfom{"RFOM", 5, 1, Access::rs};      ///< let the oldest go
        static constexpr Field fields[]{fmp, full, fovr, rfom};
        static constexpr Register reg{"RFR", 0x00C, 0x0000'0000, fields, Repeat{fifos, 0x04, 0}};
    };

    /// Interrupt enable register.
    struct Ier {
        static constexpr Field tmeie{"TMEIE", 0};
        static constexpr Field fmpie0{"FMPIE0", 1};
        static constexpr Field ffie0{"FFIE0", 2};
        static constexpr Field fovie0{"FOVIE0", 3};
        static constexpr Field fmpie1{"FMPIE1", 4};
        static constexpr Field ffie1{"FFIE1", 5};
        static constexpr Field fovie1{"FOVIE1", 6};
        static constexpr Field ewgie{"EWGIE", 8};
        static constexpr Field epvie{"EPVIE", 9};
        static constexpr Field bofie{"BOFIE", 10};
        static constexpr Field lecie{"LECIE", 11};
        static constexpr Field errie{"ERRIE", 15};
        static constexpr Field wkuie{"WKUIE", 16};
        static constexpr Field slkie{"SLKIE", 17};
        static constexpr Field fields[]{tmeie,  fmpie0, ffie0, fovie0, fmpie1, ffie1, fovie1,
                                        ewgie, epvie,  bofie, lecie,  errie,  wkuie, slkie};
        static constexpr Register reg{"IER", 0x014, 0x0000'0000, fields};
    };

    /// Error status register.
    struct Esr {
        static constexpr Field ewgf{"EWGF", 0, 1, Access::r};     ///< a counter at 96 or more
        static constexpr Field epvf{"EPVF", 1, 1, Access::r};     ///< a counter past 127
        static constexpr Field boff{"BOFF", 2, 1, Access::r};     ///< TEC past 255
        static constexpr Field lec{"LEC", 4, 3};                  ///< the last error; software may set it to 7
        static constexpr Field tec{"TEC", 16, 8, Access::r};
        static constexpr Field rec{"REC", 24, 8, Access::r};
        static constexpr Field fields[]{ewgf, epvf, boff, lec, tec, rec};
        static constexpr Register reg{"ESR", 0x018, 0x0000'0000, fields};
    };

    /// Bit timing register, every field of it one less than what it counts.
    struct Btr {
        static constexpr Field brp{"BRP", 0, 10, initialization};
        static constexpr Field ts1{"TS1", 16, 4, initialization};
        static constexpr Field ts2{"TS2", 20, 3, initialization};
        static constexpr Field sjw{"SJW", 24, 2, initialization};
        static constexpr Field lbkm{"LBKM", 30, 1, initialization};   ///< loop-back
        static constexpr Field silm{"SILM", 31, 1, initialization};   ///< silent
        static constexpr Field fields[]{brp, ts1, ts2, sjw, lbkm, silm};
        static constexpr Register reg{"BTR", 0x01C, 0x0123'0000, fields};
    };

    // ---- the mailboxes (32.9.3) ---------------------------------------------------

    /// A transmit mailbox. All but TXRQ is undefined after a reset.
    struct Tir {
        static constexpr Field txrq{"TXRQ", 0, 1, Access::rs};   ///< send it; the hardware clears it when it has ended
        static constexpr Field rtr{"RTR", 1};
        static constexpr Field ide{"IDE", 2};
        static constexpr Field exid{"EXID", 3, 18};              ///< an extended identifier's lower 18 bits
        static constexpr Field stid{"STID", 21, 11};             ///< a standard identifier, or an extended one's upper 11
        static constexpr Field fields[]{txrq, rtr, ide, exid, stid};
        static constexpr Register reg{"TIR", 0x180, 0x0000'0000, fields, per_mailbox};
    };
    struct Tdtr {
        static constexpr Field dlc{"DLC", 0, 4};
        static constexpr Field tgt{"TGT", 8};                    ///< time-triggered mode: TIME sent as the last two bytes
        static constexpr Field time{"TIME", 16, 16};
        static constexpr Field fields[]{dlc, tgt, time};
        static constexpr Register reg{"TDTR", 0x184, 0x0000'0000, fields, per_mailbox};
    };
    /// Data bytes 0 to 3, byte 0 lowest, and 4 to 7.
    struct Tdlr {
        static constexpr Field data0{"DATA0", 0, 8};
        static constexpr Field data1{"DATA1", 8, 8};
        static constexpr Field data2{"DATA2", 16, 8};
        static constexpr Field data3{"DATA3", 24, 8};
        static constexpr Field fields[]{data0, data1, data2, data3};
        static constexpr Register reg{"TDLR", 0x188, 0x0000'0000, fields, per_mailbox};
    };
    struct Tdhr {
        static constexpr Field data4{"DATA4", 0, 8};
        static constexpr Field data5{"DATA5", 8, 8};
        static constexpr Field data6{"DATA6", 16, 8};
        static constexpr Field data7{"DATA7", 24, 8};
        static constexpr Field fields[]{data4, data5, data6, data7};
        static constexpr Register reg{"TDHR", 0x18C, 0x0000'0000, fields, per_mailbox};
    };

    /// A receive FIFO's output mailbox: its oldest frame, undefined while
    /// the FIFO is empty.
    struct Rir {
        static constexpr Field rtr{"RTR", 1, 1, Access::r};
        static constexpr Field ide{"IDE", 2, 1, Access::r};
        static constexpr Field exid{"EXID", 3, 18, Access::r};
        static constexpr Field stid{"STID", 21, 11, Access::r};
        static constexpr Field fields[]{rtr, ide, exid, stid};
        static constexpr Register reg{"RIR", 0x1B0, 0x0000'0000, fields, per_fifo};
    };
    struct Rdtr {
        static constexpr Field dlc{"DLC", 0, 4, Access::r};
        static constexpr Field fmi{"FMI", 8, 8, Access::r};      ///< which filter let the frame in
        static constexpr Field time{"TIME", 16, 16, Access::r};
        static constexpr Field fields[]{dlc, fmi, time};
        static constexpr Register reg{"RDTR", 0x1B4, 0x0000'0000, fields, per_fifo};
    };
    struct Rdlr {
        static constexpr Field data0{"DATA0", 0, 8, Access::r};
        static constexpr Field data1{"DATA1", 8, 8, Access::r};
        static constexpr Field data2{"DATA2", 16, 8, Access::r};
        static constexpr Field data3{"DATA3", 24, 8, Access::r};
        static constexpr Field fields[]{data0, data1, data2, data3};
        static constexpr Register reg{"RDLR", 0x1B8, 0x0000'0000, fields, per_fifo};
    };
    struct Rdhr {
        static constexpr Field data4{"DATA4", 0, 8, Access::r};
        static constexpr Field data5{"DATA5", 8, 8, Access::r};
        static constexpr Field data6{"DATA6", 16, 8, Access::r};
        static constexpr Field data7{"DATA7", 24, 8, Access::r};
        static constexpr Field fields[]{data4, data5, data6, data7};
        static constexpr Register reg{"RDHR", 0x1BC, 0x0000'0000, fields, per_fifo};
    };

    // ---- the filters (32.9.4): one table, the first instance's ----------------------

    /// Filter master register. Bits 31 to 14 are reserved and read as the
    /// reset value has them.
    struct Fmr {
        static constexpr Field finit{"FINIT", 0};                ///< the banks may be shaped; reception stops
        static constexpr Field can2sb{"CAN2SB", 8, 6};           ///< the second instance's first bank
        static constexpr Field fields[]{finit, can2sb};
        static constexpr Register reg{"FMR", 0x200, 0x2A1C'0E01, fields};
    };
    /// One bit a bank in each of the four: identifiers or masks, one word or
    /// two half-words, the FIFO, in use.
    struct Fm1r {
        static constexpr Field fbm{"FBM", 0, 28, filter_initialization};
        static constexpr Field fields[]{fbm};
        static constexpr Register reg{"FM1R", 0x204, 0x0000'0000, fields};
    };
    struct Fs1r {
        static constexpr Field fsc{"FSC", 0, 28, filter_initialization};
        static constexpr Field fields[]{fsc};
        static constexpr Register reg{"FS1R", 0x20C, 0x0000'0000, fields};
    };
    struct Ffa1r {
        static constexpr Field ffa{"FFA", 0, 28, filter_initialization};
        static constexpr Field fields[]{ffa};
        static constexpr Register reg{"FFA1R", 0x214, 0x0000'0000, fields};
    };
    struct Fa1r {
        static constexpr Field fact{"FACT", 0, 28};
        static constexpr Field fields[]{fact};
        static constexpr Register reg{"FA1R", 0x21C, 0x0000'0000, fields};
    };
    /// A bank's two values, undefined after a reset.
    struct Fr1 {
        static constexpr Field fb{"FB", 0, 32};
        static constexpr Field fields[]{fb};
        static constexpr Register reg{"FR1", 0x240, 0x0000'0000, fields, per_bank};
    };
    struct Fr2 {
        static constexpr Field fb{"FB", 0, 32};
        static constexpr Field fields[]{fb};
        static constexpr Register reg{"FR2", 0x244, 0x0000'0000, fields, per_bank};
    };

    static constexpr Register registers[]{Mcr::reg,  Msr::reg,  Tsr::reg,  Rfr::reg,  Ier::reg,   Esr::reg,  Btr::reg,
                                          Tir::reg,  Tdtr::reg, Tdlr::reg, Tdhr::reg, Rir::reg,   Rdtr::reg, Rdlr::reg,
                                          Rdhr::reg, Fmr::reg,  Fm1r::reg, Fs1r::reg, Ffa1r::reg, Fa1r::reg, Fr1::reg,
                                          Fr2::reg};
    static constexpr RegisterBlock block{"bxcan", 0x320, registers};

    /// The block's map: `Word` is a memory-mapped register on a chip and a
    /// model's word on the host.
    template <typename Word>
    struct TxMailbox {
        Word TIR;
        Word TDTR;
        Word TDLR;
        Word TDHR;
    };
    template <typename Word>
    struct RxMailbox {
        Word RIR;
        Word RDTR;
        Word RDLR;
        Word RDHR;
    };
    template <typename Word>
    struct Bank {
        Word FR1;
        Word FR2;
    };
    template <typename Word>
    struct Block {
        Word MCR;
        Word MSR;
        Word TSR;
        Word RFR[fifos];
        Word IER;
        Word ESR;
        Word BTR;
        uint32_t reserved0[88];
        TxMailbox<Word> tx[mailboxes];
        RxMailbox<Word> rx[fifos];
        uint32_t reserved1[12];
        Word FMR;
        Word FM1R;
        uint32_t reserved2;
        Word FS1R;
        uint32_t reserved3;
        Word FFA1R;
        uint32_t reserved4;
        Word FA1R;
        uint32_t reserved5[8];
        Bank<Word> bank[banks_most];
    };
};

static_assert(well_formed(BxcanRegs::block));
static_assert(BxcanRegs::initialization.mask == BxcanRegs::Msr::inak &&
              BxcanRegs::initialization.offset == BxcanRegs::Msr::reg.offset &&
              BxcanRegs::filter_initialization.mask == BxcanRegs::Fmr::finit &&
              BxcanRegs::filter_initialization.offset == BxcanRegs::Fmr::reg.offset);
static_assert(offsetof(BxcanRegs::Block<MmioWord>, RFR) == BxcanRegs::Rfr::reg.offset &&
              offsetof(BxcanRegs::Block<MmioWord>, BTR) == BxcanRegs::Btr::reg.offset &&
              offsetof(BxcanRegs::Block<MmioWord>, tx) == BxcanRegs::Tir::reg.offset &&
              sizeof(BxcanRegs::TxMailbox<MmioWord>) == BxcanRegs::per_mailbox.stride &&
              offsetof(BxcanRegs::Block<MmioWord>, rx) == BxcanRegs::Rir::reg.offset &&
              sizeof(BxcanRegs::RxMailbox<MmioWord>) == BxcanRegs::per_fifo.stride &&
              offsetof(BxcanRegs::Block<MmioWord>, FMR) == BxcanRegs::Fmr::reg.offset &&
              offsetof(BxcanRegs::Block<MmioWord>, FS1R) == BxcanRegs::Fs1r::reg.offset &&
              offsetof(BxcanRegs::Block<MmioWord>, FFA1R) == BxcanRegs::Ffa1r::reg.offset &&
              offsetof(BxcanRegs::Block<MmioWord>, FA1R) == BxcanRegs::Fa1r::reg.offset &&
              offsetof(BxcanRegs::Block<MmioWord>, bank) == BxcanRegs::Fr1::reg.offset &&
              sizeof(BxcanRegs::Bank<MmioWord>) == BxcanRegs::per_bank.stride &&
              sizeof(BxcanRegs::Block<MmioWord>) == BxcanRegs::block.size,
              "the map and the description put a register at one offset");

} // namespace brio
