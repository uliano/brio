/*
 * rtc_v3_h5.hpp
 *
 * The registers of ST's real-time clock, version 3, as the STM32H5 has it:
 * version 3 (brio/st/regs/rtc_v3.hpp) with a binary mode that turns the
 * sub-seconds into a 32-bit counter, flags that the hardware can clear by
 * itself, a lower-power calibration, and the security and the privilege of
 * its registers. This file is the description the driver
 * (brio/st/rtc_v2.hpp), the host's model (brio/host/sim_rtc_v2.hpp) and
 * the suite are written against, in the words of util/register.hpp.
 *
 * The source is the manual: RM0481 Rev 5 section 51.6, one copy for the
 * STM32H523/H533/H543/H553/H562/H563/H573. The device headers and the SVD file were
 * compared with it field by field (test/st_registers says how, and lists
 * where one of them disagrees and which source is right). The STM32H503
 * has the block without the security in a manual of its own; its header is
 * compared here, and what it lacks is listed there.
 *
 * A register whose fields and place are version 3's is named from there.
 * The two alarm write flags of version 3 are gone from ICSR: this block
 * takes an alarm's registers whenever the alarm is off (51.6.16).
 */

#pragma once

#include <stddef.h>

#include "st/regs/rtc_v3.hpp"
#include "util/register.hpp"

namespace brio {

struct RtcV3H5Regs {
    /// The write protection covers the initialization (TR, DR, PRER, INIT,
    /// BIN, BCDU, FMT) and the calibration (CALR, SHIFTR, ADD1H, SUB1H,
    /// REFCKON) alone (51.3.11).
    static constexpr bool key_covers_all = false;

    static constexpr Lock alarm_a_on{"ALRAE", 0x18, 1u << 8};
    static constexpr Lock alarm_b_on{"ALRBE", 0x18, 1u << 9};
    static constexpr Lock wakeup_on{"WUTE", 0x18, 1u << 10};
    static constexpr Lock stamp_on{"TSE", 0x18, 1u << 11};

    using Tr = RtcV3Regs::Tr;          ///< 51.6.1
    using Dr = RtcV3Regs::Dr;          ///< 51.6.2
    using Prer = RtcV3Regs::Prer;      ///< 51.6.5
    using Wpr = RtcV3Regs::Wpr;        ///< 51.6.10
    using Shiftr = RtcV3Regs::Shiftr;  ///< 51.6.12
    using Tstr = RtcV3Regs::Tstr;      ///< 51.6.13
    using Tsdr = RtcV3Regs::Tsdr;      ///< 51.6.14
    using Alrmar = RtcV3Regs::Alrmar;  ///< 51.6.16
    using Alrmbr = RtcV3Regs::Alrmbr;  ///< 51.6.18

    /// Sub-second register (51.6.3): the synchronous prescaler's counter
    /// going down from PREDIV_S, or a free counter of 32 bits (ICSR.BIN).
    struct Ssr {
        static constexpr Field ss{"SS", 0, 32, Access::r};
        static constexpr Field fields[]{ss};
        static constexpr Register reg{"SSR", 0x08, 0x0000'0000, fields};
    };

    /// Initialization control and status register (51.6.4).
    struct Icsr {
        static constexpr Field wutwf{"WUTWF", 2, 1, Access::r};
        static constexpr Field shpf{"SHPF", 3, 1, Access::r};
        static constexpr Field inits{"INITS", 4, 1, Access::r};      ///< the year is not 0
        static constexpr Field rsf{"RSF", 5, 1, Access::rc_w0};
        static constexpr Field initf{"INITF", 6, 1, Access::r};
        static constexpr Field init{"INIT", 7};
        static constexpr Field bin{"BIN", 8, 2};                     ///< 0 = BCD, 1 = binary, 2 and 3 = both
        static constexpr Field bcdu{"BCDU", 10, 3};                  ///< both: a second each 2^(8 + n) ck_apre
        static constexpr Field recalpf{"RECALPF", 16, 1, Access::r};
        static constexpr Field fields[]{wutwf, shpf, inits, rsf, initf, init, bin, bcdu, recalpf};
        static constexpr Register reg{"ICSR", 0x0C, 0x0000'0007, fields};
    };

    /// Wake-up timer's reload, and the count at which the hardware clears
    /// the flag (51.6.6).
    struct Wutr {
        static constexpr Field wut{"WUT", 0, 16, wakeup_on};
        static constexpr Field wutoclr{"WUTOCLR", 16, 16, wakeup_on};
        static constexpr Field fields[]{wut, wutoclr};
        static constexpr Register reg{"WUTR", 0x14, 0x0000'FFFF, fields};
    };

    /// Control register (51.6.7): version 3's fields, and three more.
    struct Cr : RtcV3Regs::Cr {
        static constexpr Field ssruie{"SSRUIE", 7};
        static constexpr Field alrafclr{"ALRAFCLR", 27};
        static constexpr Field alrbfclr{"ALRBFCLR", 28};
        static constexpr Field fields[]{wucksel, tsedge, refckon, bypshad, fmt,    ssruie,   alrae,    alrbe,       wute,          tse,
                                        alraie,  alrbie, wutie,   tsie,    add1h,  sub1h,    bkp,      cosel,       pol,           osel,
                                        coe,     itse,   tampts,  tampoe,  alrafclr, alrbfclr, tampalrm_pu, tampalrm_type, out2en};
        static constexpr Register reg{"CR", 0x18, 0x0000'0000, fields};
    };

    /// Who may write what: the privileged world and the secure one
    /// (51.6.8, 51.6.9).
    struct Privcfgr {
        static constexpr Field fields[]{
            {"ALRAPRIV", 0}, {"ALRBPRIV", 1}, {"WUTPRIV", 2}, {"TSPRIV", 3},
            {"CALPRIV", 13}, {"INITPRIV", 14}, {"PRIV", 15},
        };
        static constexpr Register reg{"PRIVCFGR", 0x1C, 0x0000'0000, fields};
    };
    struct Seccfgr {
        static constexpr Field fields[]{
            {"ALRASEC", 0}, {"ALRBSEC", 1}, {"WUTSEC", 2}, {"TSSEC", 3},
            {"CALSEC", 13}, {"INITSEC", 14}, {"SEC", 15},
        };
        static constexpr Register reg{"SECCFGR", 0x20, 0x0000'0000, fields};
    };

    /// Smooth calibration (51.6.11).
    struct Calr {
        static constexpr Field calm{"CALM", 0, 9};                   ///< pulses left out of 2^20
        static constexpr Field lpcal{"LPCAL", 12};                   ///< the window counts ck_apre
        static constexpr Field calw16{"CALW16", 13};
        static constexpr Field calw8{"CALW8", 14};
        static constexpr Field calp{"CALP", 15};                     ///< a pulse more every 2^11
        static constexpr Field fields[]{calm, lpcal, calw16, calw8, calp};
        static constexpr Register reg{"CALR", 0x28, 0x0000'0000, fields};
    };

    /// The calendar's sub-seconds at a timestamp (51.6.15).
    struct Tsssr {
        static constexpr Field ss{"SS", 0, 32, Access::r};
        static constexpr Field fields[]{ss};
        static constexpr Register reg{"TSSSR", 0x38, 0x0000'0000, fields};
    };

    /// The two alarms' sub-seconds (51.6.17, 51.6.19) and the whole
    /// counter's value behind them (51.6.25, 51.6.26): ALRxBINR's low 15
    /// bits are ALRMxSSR's SS, one storage seen twice.
    template <const Lock& on>
    struct Alrmssr {
        static constexpr Field ss{"SS", 0, 15, on};
        static constexpr Field maskss{"MASKSS", 24, 6, on};
        static constexpr Field ssclr{"SSCLR", 31, 1, on};            ///< binary mode: the counter reloads at the match
        static constexpr Field fields[]{ss, maskss, ssclr};
    };
    struct Alrmassr : Alrmssr<alarm_a_on> {
        static constexpr Register reg{"ALRMASSR", 0x44, 0x0000'0000, fields};
    };
    struct Alrmbssr : Alrmssr<alarm_b_on> {
        static constexpr Register reg{"ALRMBSSR", 0x4C, 0x0000'0000, fields};
    };
    struct Alrabinr {
        static constexpr Field ss{"SS", 0, 32, alarm_a_on};
        static constexpr Field fields[]{ss};
        static constexpr Register reg{"ALRABINR", 0x70, 0x0000'0000, fields};
    };
    struct Alrbbinr {
        static constexpr Field ss{"SS", 0, 32, alarm_b_on};
        static constexpr Field fields[]{ss};
        static constexpr Register reg{"ALRBBINR", 0x74, 0x0000'0000, fields};
    };

    /// The flags (51.6.20), the same through the interrupt enables for the
    /// non-secure and the secure world (51.6.21, 51.6.22), and the ones
    /// that clear them (51.6.23): version 3's, and the counter's underflow.
    struct Sr : RtcV3Regs::Sr {
        static constexpr Field ssruf{"SSRUF", 6, 1, Access::r};
        static constexpr Field fields[]{alraf, alrbf, wutf, tsf, tsovf, itsf, ssruf};
        static constexpr Register reg{"SR", 0x50, 0x0000'0000, fields};
    };
    struct Misr : RtcV3Regs::Misr {
        static constexpr Field ssrumf{"SSRUMF", 6, 1, Access::r};
        static constexpr Field fields[]{alramf, alrbmf, wutmf, tsmf, tsovmf, itsmf, ssrumf};
        static constexpr Register reg{"MISR", 0x54, 0x0000'0000, fields};
    };
    struct Smisr {
        static constexpr Register reg{"SMISR", 0x58, 0x0000'0000, Misr::fields};
    };
    struct Scr : RtcV3Regs::Scr {
        static constexpr Field cssruf{"CSSRUF", 6, 1, Access::w};
        static constexpr Field fields[]{calraf, calrbf, cwutf, ctsf, ctsovf, citsf, cssruf};
        static constexpr Register reg{"SCR", 0x5C, 0x0000'0000, fields};
    };

    /// Option register (51.6.24).
    struct Or {
        static constexpr Field out2_rmp{"OUT2_RMP", 0};              ///< RTC_OUT2: 0 = PI8, 1 = PB2
        static constexpr Field fields[]{out2_rmp};
        static constexpr Register reg{"OR", 0x60, 0x0000'0000, fields};
    };

    static constexpr Register registers[]{Tr::reg,      Dr::reg,       Ssr::reg,    Icsr::reg, Prer::reg,   Wutr::reg,     Cr::reg,
                                          Privcfgr::reg, Seccfgr::reg, Wpr::reg,    Calr::reg, Shiftr::reg, Tstr::reg,     Tsdr::reg,
                                          Tsssr::reg,   Alrmar::reg,   Alrmassr::reg, Alrmbr::reg, Alrmbssr::reg, Sr::reg, Misr::reg,
                                          Smisr::reg,   Scr::reg,      Or::reg,     Alrabinr::reg, Alrbbinr::reg};
    static constexpr RegisterBlock block{"rtc_v3_h5", 0x78, registers};

    /// The block's map: `Word` is a memory-mapped register on a chip and a
    /// model's word on the host.
    template <typename Word>
    struct Block {
        Word TR;
        Word DR;
        Word SSR;
        Word ICSR;
        Word PRER;
        Word WUTR;
        Word CR;
        Word PRIVCFGR;
        Word SECCFGR;
        Word WPR;
        Word CALR;
        Word SHIFTR;
        Word TSTR;
        Word TSDR;
        Word TSSSR;
        Word RESERVED0;
        Word ALRMAR;
        Word ALRMASSR;
        Word ALRMBR;
        Word ALRMBSSR;
        Word SR;
        Word MISR;
        Word SMISR;
        Word SCR;
        Word OR;
        Word RESERVED1[3];
        Word ALRABINR;
        Word ALRBBINR;
    };
};

static_assert(well_formed(RtcV3H5Regs::block));
static_assert(RtcV3H5Regs::alarm_a_on.offset == RtcV3H5Regs::Cr::reg.offset &&
              RtcV3H5Regs::alarm_a_on.mask == RtcV3H5Regs::Cr::alrae && RtcV3H5Regs::alarm_b_on.mask == RtcV3H5Regs::Cr::alrbe &&
              RtcV3H5Regs::wakeup_on.mask == RtcV3H5Regs::Cr::wute && RtcV3H5Regs::stamp_on.mask == RtcV3H5Regs::Cr::tse);
static_assert(offsetof(RtcV3H5Regs::Block<MmioWord>, WPR) == RtcV3H5Regs::Wpr::reg.offset &&
              offsetof(RtcV3H5Regs::Block<MmioWord>, ALRMAR) == RtcV3H5Regs::Alrmar::reg.offset &&
              offsetof(RtcV3H5Regs::Block<MmioWord>, OR) == RtcV3H5Regs::Or::reg.offset &&
              offsetof(RtcV3H5Regs::Block<MmioWord>, ALRABINR) == RtcV3H5Regs::Alrabinr::reg.offset &&
              sizeof(RtcV3H5Regs::Block<MmioWord>) == RtcV3H5Regs::block.size,
              "the map and the description put a register at one offset");

} // namespace brio
