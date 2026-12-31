/*
 * gpdma_v1.hpp
 *
 * The registers of ST's general purpose direct memory access controller
 * (GPDMA), version 1: eight channels, each with a FIFO, a register file a
 * linked list in memory can reload, and an interrupt line of its own. The
 * STM32H5 carries two of them. This file is the description the driver
 * (brio/st/gpdma_v1.hpp), the host's model (brio/host/sim_gpdma_v1.hpp) and
 * the bench suite are written against, in the words of util/register.hpp.
 *
 * The source is the manual, RM0481 Rev 5 section 16.8; the section numbers
 * below are its own. The device headers and the SVD file of the family were
 * compared with it field by field (test/st_registers says how, and lists
 * where one of them disagrees and which source is right).
 *
 * THE CHANNELS. Channel x's registers sit at the same offsets in a window
 * of 0x80 bytes, the first at 0x50. A channel's register is described once,
 * with `Repeat`, and called here by its name in the device headers, C for
 * "channel x" and the manual's name after it: GPDMA_CxTR1 is CTR1. The
 * channels are not all alike (table 140): 6 and 7 can repeat a block and
 * step their addresses in two dimensions, so CBR1 and CLLR have more fields
 * there and CTR3 and CBR2 exist only there. CBR1 and CLLR are described
 * twice, for channels 0 to 5 and for 6 and 7.
 *
 * THE LOCK is one rule: every register of a channel's transfer "must be
 * written when EN = 0" and is "read-only when EN = 1", and so are LSM, LAP
 * and PRIO in CCR. The lock names channel 0's EN; copy x of a register is
 * locked by copy x of CCR. A channel's bits in SECCFGR and PRIVCFGR are
 * locked by that channel's EN.
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include "util/register.hpp"

namespace brio {

struct GpdmaV1Regs {
    static constexpr uint8_t channels = 8;
    /// The first channel's window and how far apart two of them are.
    static constexpr uint16_t first_channel = 0x50;
    static constexpr uint16_t channel_stride = 0x80;
    /// The first of the two channels with the second dimension.
    static constexpr uint8_t first_2d = 6;

    static constexpr Lock enabled{"EN", 0x64, 1u << 0};
    static constexpr Lock enabled_2d{"EN", 0x64 + 6 * 0x80, 1u << 0};
    /// Each channel's EN, for the registers that hold a bit a channel.
    static constexpr Lock enabled_x[]{
        {"C0CR.EN", 0x064, 1u << 0}, {"C1CR.EN", 0x0E4, 1u << 0}, {"C2CR.EN", 0x164, 1u << 0},
        {"C3CR.EN", 0x1E4, 1u << 0}, {"C4CR.EN", 0x264, 1u << 0}, {"C5CR.EN", 0x2E4, 1u << 0},
        {"C6CR.EN", 0x364, 1u << 0}, {"C7CR.EN", 0x3E4, 1u << 0}};

    static constexpr Repeat every_channel{8, 0x80, 0};
    static constexpr Repeat channels_0_to_5{6, 0x80, 0};
    static constexpr Repeat channels_6_and_7{2, 0x80, 6};

    // ---- the controller's own ------------------------------------------------

    /// Secure configuration register (16.8.1): with TrustZone off it is not
    /// used, and every channel is nonsecure.
    struct Seccfgr {
        static constexpr Field fields[]{{"SEC0", 0, 1, enabled_x[0]}, {"SEC1", 1, 1, enabled_x[1]},
                                        {"SEC2", 2, 1, enabled_x[2]}, {"SEC3", 3, 1, enabled_x[3]},
                                        {"SEC4", 4, 1, enabled_x[4]}, {"SEC5", 5, 1, enabled_x[5]},
                                        {"SEC6", 6, 1, enabled_x[6]}, {"SEC7", 7, 1, enabled_x[7]}};
        static constexpr Register reg{"SECCFGR", 0x00, 0x0000'0000, fields};
    };

    /// Privileged configuration register (16.8.2).
    struct Privcfgr {
        static constexpr Field fields[]{{"PRIV0", 0, 1, enabled_x[0]}, {"PRIV1", 1, 1, enabled_x[1]},
                                        {"PRIV2", 2, 1, enabled_x[2]}, {"PRIV3", 3, 1, enabled_x[3]},
                                        {"PRIV4", 4, 1, enabled_x[4]}, {"PRIV5", 5, 1, enabled_x[5]},
                                        {"PRIV6", 6, 1, enabled_x[6]}, {"PRIV7", 7, 1, enabled_x[7]}};
        static constexpr Register reg{"PRIVCFGR", 0x04, 0x0000'0000, fields};
    };

    /// Configuration lock register (16.8.3): a bit once set stays set until
    /// the controller is reset, and it freezes that channel's bits in the two
    /// registers above. It cannot be written with TrustZone off.
    struct Rcfglockr {
        static constexpr Field fields[]{{"LOCK0", 0, 1, Access::rs}, {"LOCK1", 1, 1, Access::rs},
                                        {"LOCK2", 2, 1, Access::rs}, {"LOCK3", 3, 1, Access::rs},
                                        {"LOCK4", 4, 1, Access::rs}, {"LOCK5", 5, 1, Access::rs},
                                        {"LOCK6", 6, 1, Access::rs}, {"LOCK7", 7, 1, Access::rs}};
        static constexpr Register reg{"RCFGLOCKR", 0x08, 0x0000'0000, fields};
    };

    /// The masked interrupt status, nonsecure (16.8.4) and secure (16.8.5):
    /// bit x stands while channel x has an event standing whose interrupt is
    /// enabled.
    struct Misr {
        static constexpr Field fields[]{{"MIS0", 0, 1, Access::r}, {"MIS1", 1, 1, Access::r},
                                        {"MIS2", 2, 1, Access::r}, {"MIS3", 3, 1, Access::r},
                                        {"MIS4", 4, 1, Access::r}, {"MIS5", 5, 1, Access::r},
                                        {"MIS6", 6, 1, Access::r}, {"MIS7", 7, 1, Access::r}};
        static constexpr Register reg{"MISR", 0x0C, 0x0000'0000, fields};
    };
    struct Smisr {
        static constexpr Register reg{"SMISR", 0x10, 0x0000'0000, Misr::fields};
    };

    // ---- a channel's -----------------------------------------------------------

    /// Linked-list base address register (16.8.6): the 64-Kbyte page every
    /// item of the channel's list lies in.
    struct Clbar {
        static constexpr Field lba{"LBA", 16, 16, enabled};
        static constexpr Field fields[]{lba};
        static constexpr Register reg{"CLBAR", 0x50, 0x0000'0000, fields, every_channel};
    };

    /// Flag clear register (16.8.7): a one clears the flag at the same place
    /// in CSR.
    struct Cfcr {
        static constexpr Field tcf{"TCF", 8, 1, Access::w};
        static constexpr Field htf{"HTF", 9, 1, Access::w};
        static constexpr Field dtef{"DTEF", 10, 1, Access::w};
        static constexpr Field ulef{"ULEF", 11, 1, Access::w};
        static constexpr Field usef{"USEF", 12, 1, Access::w};
        static constexpr Field suspf{"SUSPF", 13, 1, Access::w};
        static constexpr Field tof{"TOF", 14, 1, Access::w};
        static constexpr Field fields[]{tcf, htf, dtef, ulef, usef, suspf, tof};
        static constexpr Register reg{"CFCR", 0x5C, 0x0000'0000, fields, every_channel};
    };

    /// Status register (16.8.8).
    struct Csr {
        static constexpr Field idlef{"IDLEF", 0, 1, Access::r};    ///< disabled, or suspended
        static constexpr Field tcf{"TCF", 8, 1, Access::r};        ///< the transfer complete, at TCEM's level
        static constexpr Field htf{"HTF", 9, 1, Access::r};        ///< half of the block at the destination
        static constexpr Field dtef{"DTEF", 10, 1, Access::r};     ///< a bus error on a data transfer
        static constexpr Field ulef{"ULEF", 11, 1, Access::r};     ///< a bus error reading a linked-list item
        static constexpr Field usef{"USEF", 12, 1, Access::r};     ///< a setting the channel cannot run
        static constexpr Field suspf{"SUSPF", 13, 1, Access::r};   ///< the channel suspended
        static constexpr Field tof{"TOF", 14, 1, Access::r};       ///< a trigger lost
        static constexpr Field fifol{"FIFOL", 16, 8, Access::r};   ///< the FIFO's level, in destination beats
        static constexpr Field fields[]{idlef, tcf, htf, dtef, ulef, usef, suspf, tof, fifol};
        static constexpr Register reg{"CSR", 0x60, 0x0000'0001, fields, every_channel};
    };

    /// Control register (16.8.9). EN is set by software and cleared by the
    /// hardware: writing 0 to it is ignored.
    struct Ccr {
        static constexpr Field en{"EN", 0, 1, Access::rs};
        static constexpr Field reset{"RESET", 1, 1, Access::w};
        static constexpr Field susp{"SUSP", 2};
        static constexpr Field tcie{"TCIE", 8};
        static constexpr Field htie{"HTIE", 9};
        static constexpr Field dteie{"DTEIE", 10};
        static constexpr Field uleie{"ULEIE", 11};
        static constexpr Field useie{"USEIE", 12};
        static constexpr Field suspie{"SUSPIE", 13};
        static constexpr Field toie{"TOIE", 14};
        static constexpr Field lsm{"LSM", 16, 1, enabled};         ///< one linked-list item an enable
        static constexpr Field lap{"LAP", 17, 1, enabled};         ///< the port the items are read over
        static constexpr Field prio{"PRIO", 22, 2, enabled};
        static constexpr Field fields[]{en, reset, susp, tcie, htie, dteie, uleie, useie, suspie, toie, lsm, lap, prio};
        static constexpr Register reg{"CCR", 0x64, 0x0000'0000, fields, every_channel};
    };

    /// Transfer register 1 (16.8.10): the shape of a beat and of a burst at
    /// each end. A burst field holds the length less one.
    struct Ctr1 {
        static constexpr Field sdw_log2{"SDW_LOG2", 0, 2, enabled};
        static constexpr Field sinc{"SINC", 3, 1, enabled};
        static constexpr Field sbl_1{"SBL_1", 4, 6, enabled};
        static constexpr Field pam{"PAM", 11, 2, enabled};         ///< padding, truncation or packing
        static constexpr Field sbx{"SBX", 13, 1, enabled};
        static constexpr Field sap{"SAP", 14, 1, enabled};         ///< the source's port
        static constexpr Field ssec{"SSEC", 15, 1, enabled};
        static constexpr Field ddw_log2{"DDW_LOG2", 16, 2, enabled};
        static constexpr Field dinc{"DINC", 19, 1, enabled};
        static constexpr Field dbl_1{"DBL_1", 20, 6, enabled};
        static constexpr Field dbx{"DBX", 26, 1, enabled};
        static constexpr Field dhx{"DHX", 27, 1, enabled};
        static constexpr Field dap{"DAP", 30, 1, enabled};         ///< the destination's port
        static constexpr Field dsec{"DSEC", 31, 1, enabled};
        static constexpr Field fields[]{sdw_log2, sinc, sbl_1, pam,   sbx, sap, ssec,
                                        ddw_log2, dinc, dbl_1, dbx, dhx, dap, dsec};
        static constexpr Register reg{"CTR1", 0x90, 0x0000'0000, fields, every_channel};
    };

    /// Transfer register 2 (16.8.11): what paces the channel. PFREQ is
    /// implemented on channels 0 and 7 alone (table 144).
    struct Ctr2 {
        static constexpr Field reqsel{"REQSEL", 0, 8, enabled};
        static constexpr Field swreq{"SWREQ", 9, 1, enabled};      ///< memory to memory: no request
        static constexpr Field dreq{"DREQ", 10, 1, enabled};       ///< the destination asks, not the source
        static constexpr Field breq{"BREQ", 11, 1, enabled};       ///< a request a block, not a burst
        static constexpr Field pfreq{"PFREQ", 12, 1, enabled};
        static constexpr Field trigm{"TRIGM", 14, 2, enabled};
        static constexpr Field trigsel{"TRIGSEL", 16, 6, enabled};
        static constexpr Field trigpol{"TRIGPOL", 24, 2, enabled};
        static constexpr Field tcem{"TCEM", 30, 2, enabled};       ///< what end sets TCF and HTF
        static constexpr Field fields[]{reqsel, swreq, dreq, breq, pfreq, trigm, trigsel, trigpol, tcem};
        static constexpr Register reg{"CTR2", 0x94, 0x0000'0000, fields, every_channel};
    };

    /// Block register 1 (16.8.12 and 16.8.13): the source bytes of the block
    /// still to read. Channels 6 and 7 add the block's repetitions and the
    /// signs of the second dimension's steps.
    struct Cbr1 {
        static constexpr Field bndt{"BNDT", 0, 16, enabled};
        static constexpr Field fields[]{bndt};
        static constexpr Register reg{"CBR1", 0x98, 0x0000'0000, fields, channels_0_to_5};
    };
    struct Cbr1Two {
        static constexpr Field bndt{"BNDT", 0, 16, enabled_2d};
        static constexpr Field brc{"BRC", 16, 11, enabled_2d};
        static constexpr Field sdec{"SDEC", 28, 1, enabled_2d};
        static constexpr Field ddec{"DDEC", 29, 1, enabled_2d};
        static constexpr Field brsdec{"BRSDEC", 30, 1, enabled_2d};
        static constexpr Field brddec{"BRDDEC", 31, 1, enabled_2d};
        static constexpr Field fields[]{bndt, brc, sdec, ddec, brsdec, brddec};
        static constexpr Register reg{"CBR1", 0x98 + 6 * 0x80, 0x0000'0000, fields, channels_6_and_7};
    };

    /// The addresses (16.8.14, 16.8.15). CDAR advances "after each completed
    /// destination burst".
    struct Csar {
        static constexpr Field sa{"SA", 0, 32, enabled};
        static constexpr Field fields[]{sa};
        static constexpr Register reg{"CSAR", 0x9C, 0x0000'0000, fields, every_channel};
    };
    struct Cdar {
        static constexpr Field da{"DA", 0, 32, enabled};
        static constexpr Field fields[]{da};
        static constexpr Register reg{"CDAR", 0xA0, 0x0000'0000, fields, every_channel};
    };

    /// Transfer register 3 (16.8.16) and block register 2 (16.8.17), of
    /// channels 6 and 7: the steps between two bursts and between two blocks.
    struct Ctr3 {
        static constexpr Field sao{"SAO", 0, 13, enabled_2d};
        static constexpr Field dao{"DAO", 16, 13, enabled_2d};
        static constexpr Field fields[]{sao, dao};
        static constexpr Register reg{"CTR3", 0xA4 + 6 * 0x80, 0x0000'0000, fields, channels_6_and_7};
    };
    struct Cbr2 {
        static constexpr Field brsao{"BRSAO", 0, 16, enabled_2d};
        static constexpr Field brdao{"BRDAO", 16, 16, enabled_2d};
        static constexpr Field fields[]{brsao, brdao};
        static constexpr Register reg{"CBR2", 0xA8 + 6 * 0x80, 0x0000'0000, fields, channels_6_and_7};
    };

    /// Linked-list address register (16.8.18 and 16.8.19): where the next item
    /// is, and which registers it holds, in the order of the bits from UT1
    /// down. All zero: this block is the channel's last.
    struct Cllr {
        static constexpr Field la{"LA", 2, 14, enabled};
        static constexpr Field ull{"ULL", 16, 1, enabled};
        static constexpr Field uda{"UDA", 27, 1, enabled};
        static constexpr Field usa{"USA", 28, 1, enabled};
        static constexpr Field ub1{"UB1", 29, 1, enabled};
        static constexpr Field ut2{"UT2", 30, 1, enabled};
        static constexpr Field ut1{"UT1", 31, 1, enabled};
        static constexpr Field fields[]{la, ull, uda, usa, ub1, ut2, ut1};
        static constexpr Register reg{"CLLR", 0xCC, 0x0000'0000, fields, channels_0_to_5};
    };
    struct CllrTwo {
        static constexpr Field la{"LA", 2, 14, enabled_2d};
        static constexpr Field ull{"ULL", 16, 1, enabled_2d};
        static constexpr Field ub2{"UB2", 25, 1, enabled_2d};
        static constexpr Field ut3{"UT3", 26, 1, enabled_2d};
        static constexpr Field uda{"UDA", 27, 1, enabled_2d};
        static constexpr Field usa{"USA", 28, 1, enabled_2d};
        static constexpr Field ub1{"UB1", 29, 1, enabled_2d};
        static constexpr Field ut2{"UT2", 30, 1, enabled_2d};
        static constexpr Field ut1{"UT1", 31, 1, enabled_2d};
        static constexpr Field fields[]{la, ull, ub2, ut3, uda, usa, ub1, ut2, ut1};
        static constexpr Register reg{"CLLR", 0xCC + 6 * 0x80, 0x0000'0000, fields, channels_6_and_7};
    };

    static constexpr Register registers[]{Seccfgr::reg, Privcfgr::reg, Rcfglockr::reg, Misr::reg, Smisr::reg,
                                          Clbar::reg,   Cfcr::reg,     Csr::reg,       Ccr::reg,  Ctr1::reg,
                                          Ctr2::reg,    Cbr1::reg,     Cbr1Two::reg,   Csar::reg, Cdar::reg,
                                          Ctr3::reg,    Cbr2::reg,     Cllr::reg,      CllrTwo::reg};
    static constexpr RegisterBlock block{"gpdma_v1", 0x450, registers};

    /// One channel's window. CTR3 and CBR2 answer on channels 6 and 7 alone.
    template <typename Word>
    struct Channel {
        Word CLBAR;
        Word reserved_54[2];
        Word CFCR;
        Word CSR;
        Word CCR;
        Word reserved_68[10];
        Word CTR1;
        Word CTR2;
        Word CBR1;
        Word CSAR;
        Word CDAR;
        Word CTR3;
        Word CBR2;
        Word reserved_ac[8];
        Word CLLR;
    };

    /// The block's map: `Word` is a memory-mapped register on a chip and a
    /// model's word on the host.
    template <typename Word>
    struct Block {
        Word SECCFGR;
        Word PRIVCFGR;
        Word RCFGLOCKR;
        Word MISR;
        Word SMISR;
        Word reserved_14[15];
        Channel<Word> channel[channels];
    };
};

static_assert(well_formed(GpdmaV1Regs::block));
static_assert(GpdmaV1Regs::enabled.mask == GpdmaV1Regs::Ccr::en &&
              GpdmaV1Regs::enabled.offset == GpdmaV1Regs::Ccr::reg.offset &&
              GpdmaV1Regs::enabled_2d.offset ==
                  GpdmaV1Regs::Ccr::reg.offset + GpdmaV1Regs::first_2d * GpdmaV1Regs::channel_stride);
/// 16.8.7 to 16.8.9: a flag, its clear bit and its interrupt's enable share
/// a place, which is what lets a handler use one mask for the three.
static_assert(GpdmaV1Regs::Csr::reg.defined() ==
                  (GpdmaV1Regs::Cfcr::reg.defined() | GpdmaV1Regs::Csr::idlef | GpdmaV1Regs::Csr::fifol) &&
              GpdmaV1Regs::Ccr::tcie.mask == GpdmaV1Regs::Csr::tcf &&
              GpdmaV1Regs::Ccr::htie.mask == GpdmaV1Regs::Csr::htf &&
              GpdmaV1Regs::Ccr::dteie.mask == GpdmaV1Regs::Csr::dtef &&
              GpdmaV1Regs::Ccr::uleie.mask == GpdmaV1Regs::Csr::ulef &&
              GpdmaV1Regs::Ccr::useie.mask == GpdmaV1Regs::Csr::usef &&
              GpdmaV1Regs::Ccr::suspie.mask == GpdmaV1Regs::Csr::suspf &&
              GpdmaV1Regs::Ccr::toie.mask == GpdmaV1Regs::Csr::tof);
static_assert(sizeof(GpdmaV1Regs::Channel<MmioWord>) == GpdmaV1Regs::channel_stride &&
              offsetof(GpdmaV1Regs::Block<MmioWord>, channel) == GpdmaV1Regs::first_channel &&
              offsetof(GpdmaV1Regs::Channel<MmioWord>, CCR) + 0x50 == GpdmaV1Regs::Ccr::reg.offset &&
              offsetof(GpdmaV1Regs::Channel<MmioWord>, CTR1) + 0x50 == GpdmaV1Regs::Ctr1::reg.offset &&
              offsetof(GpdmaV1Regs::Channel<MmioWord>, CLLR) + 0x50 == GpdmaV1Regs::Cllr::reg.offset &&
              sizeof(GpdmaV1Regs::Block<MmioWord>) == GpdmaV1Regs::block.size,
              "the map and the description put a register at one offset");

} // namespace brio
