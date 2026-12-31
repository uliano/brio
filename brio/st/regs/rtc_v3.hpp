/*
 * rtc_v3.hpp
 *
 * The registers of ST's real-time clock, version 3: the calendar, the two
 * alarms, the wake-up timer, the timestamp and the smooth calibration of
 * version 2, with the flags moved out of the control words into a status,
 * a masked status and a clear register, and the tampers and the backup
 * registers moved out into a block of their own, the TAMP
 * (brio/st/regs/tamp_g0.hpp). The STM32G0 and the STM32G4 carry it. This
 * file is the description the driver (brio/st/rtc_v2.hpp), the host's
 * model (brio/host/sim_rtc_v2.hpp) and the suite are written against, in
 * the words of util/register.hpp.
 *
 * The source is the manual, read in two copies that agree but for the pad
 * of RTC_OUT2: RM0444 Rev 6 section 30.6 (STM32G0) and RM0440 Rev 9
 * section 37.6 (STM32G4). Section numbers below are RM0444's; RM0440's
 * 37.6.n is 30.6.n. The device headers and the SVD files of both families
 * were compared with it field by field (test/st_registers says how, and
 * lists where one of them disagrees and which source is right).
 *
 * A register whose fields and place are version 2's is named from there.
 * As in version 2, what the initialization mode and the write protection
 * hold back is the driver's and the model's to state; the locks below are
 * the fields that must be left alone while the bit that uses them is set.
 */

#pragma once

#include <stddef.h>

#include "st/regs/rtc_v2.hpp"
#include "util/register.hpp"

namespace brio {

struct RtcV3Regs {
    /// The write protection covers every configuration register (30.3.8).
    static constexpr bool key_covers_all = true;

    static constexpr Lock alarm_a_on{"ALRAE", 0x18, 1u << 8};
    static constexpr Lock alarm_b_on{"ALRBE", 0x18, 1u << 9};
    static constexpr Lock wakeup_on{"WUTE", 0x18, 1u << 10};
    static constexpr Lock stamp_on{"TSE", 0x18, 1u << 11};

    using Tr = RtcV2Regs::Tr;          ///< 30.6.1
    using Dr = RtcV2Regs::Dr;          ///< 30.6.2
    using Prer = RtcV2Regs::Prer;      ///< 30.6.5
    using Wpr = RtcV2Regs::Wpr;        ///< 30.6.8
    using Shiftr = RtcV2Regs::Shiftr;  ///< 30.6.10
    using Tstr = RtcV2Regs::Tstr;      ///< 30.6.11
    using Tsdr = RtcV2Regs::Tsdr;      ///< 30.6.12
    using Tsssr = RtcV2Regs::Tsssr;    ///< 30.6.13

    /// Sub-second register (30.6.3): the synchronous prescaler's counter,
    /// going down from PREDIV_S.
    struct Ssr {
        static constexpr Field ss{"SS", 0, 16, Access::r};
        static constexpr Field fields[]{ss};
        static constexpr Register reg{"SSR", 0x08, 0x0000'0000, fields};
    };

    /// Initialization control and status register (30.6.4).
    struct Icsr {
        static constexpr Field alrawf{"ALRAWF", 0, 1, Access::r};
        static constexpr Field alrbwf{"ALRBWF", 1, 1, Access::r};
        static constexpr Field wutwf{"WUTWF", 2, 1, Access::r};
        static constexpr Field shpf{"SHPF", 3, 1, Access::r};
        static constexpr Field inits{"INITS", 4, 1, Access::r};      ///< the year is not 0
        static constexpr Field rsf{"RSF", 5, 1, Access::rc_w0};
        static constexpr Field initf{"INITF", 6, 1, Access::r};
        static constexpr Field init{"INIT", 7};
        static constexpr Field recalpf{"RECALPF", 16, 1, Access::r};
        static constexpr Field fields[]{alrawf, alrbwf, wutwf, shpf, inits, rsf, initf, init, recalpf};
        static constexpr Register reg{"ICSR", 0x0C, 0x0000'0007, fields};
    };

    /// Wake-up timer's reload (30.6.6).
    struct Wutr {
        static constexpr Field wut{"WUT", 0, 16, wakeup_on};
        static constexpr Field fields[]{wut};
        static constexpr Register reg{"WUTR", 0x14, 0x0000'FFFF, fields};
    };

    /// Control register (30.6.7).
    struct Cr {
        static constexpr Field wucksel{"WUCKSEL", 0, 3, wakeup_on};  ///< RTCCLK / 16, 8, 4, 2; 10x ck_spre; 11x and 2^16 more
        static constexpr Field tsedge{"TSEDGE", 3, 1, stamp_on};     ///< 0 = rising, 1 = falling
        static constexpr Field refckon{"REFCKON", 4};
        static constexpr Field bypshad{"BYPSHAD", 5};
        static constexpr Field fmt{"FMT", 6};                        ///< 1 = AM/PM
        static constexpr Field alrae{"ALRAE", 8};
        static constexpr Field alrbe{"ALRBE", 9};
        static constexpr Field wute{"WUTE", 10};
        static constexpr Field tse{"TSE", 11};
        static constexpr Field alraie{"ALRAIE", 12};
        static constexpr Field alrbie{"ALRBIE", 13};
        static constexpr Field wutie{"WUTIE", 14};
        static constexpr Field tsie{"TSIE", 15};
        static constexpr Field add1h{"ADD1H", 16, 1, Access::w};
        static constexpr Field sub1h{"SUB1H", 17, 1, Access::w};
        static constexpr Field bkp{"BKP", 18};                       ///< a bit for the program's daylight-saving note
        static constexpr Field cosel{"COSEL", 19};                   ///< 0 = 512 Hz, 1 = 1 Hz
        static constexpr Field pol{"POL", 20};
        static constexpr Field osel{"OSEL", 21, 2};                  ///< TAMPALRM: none, A, B, wake-up
        static constexpr Field coe{"COE", 23};
        static constexpr Field itse{"ITSE", 24};                     ///< a timestamp at the switch to VBAT
        static constexpr Field tampts{"TAMPTS", 25};
        static constexpr Field tampoe{"TAMPOE", 26};
        static constexpr Field tampalrm_pu{"TAMPALRM_PU", 29};
        static constexpr Field tampalrm_type{"TAMPALRM_TYPE", 30};   ///< 0 = push-pull, 1 = open drain
        static constexpr Field out2en{"OUT2EN", 31};
        static constexpr Field fields[]{wucksel, tsedge, refckon, bypshad, fmt,    alrae,       alrbe,         wute,  tse,
                                        alraie,  alrbie, wutie,   tsie,    add1h,  sub1h,       bkp,           cosel, pol,
                                        osel,    coe,    itse,    tampts,  tampoe, tampalrm_pu, tampalrm_type, out2en};
        static constexpr Register reg{"CR", 0x18, 0x0000'0000, fields};
    };

    /// Smooth calibration (30.6.9).
    struct Calr {
        static constexpr Field calm{"CALM", 0, 9};                   ///< RTCCLK pulses left out of 2^20
        static constexpr Field calw16{"CALW16", 13};
        static constexpr Field calw8{"CALW8", 14};
        static constexpr Field calp{"CALP", 15};                     ///< a pulse more every 2^11
        static constexpr Field fields[]{calm, calw16, calw8, calp};
        static constexpr Register reg{"CALR", 0x28, 0x0000'0000, fields};
    };

    /// The two alarms (30.6.14 to 30.6.17), each under its own alarm's lock.
    struct Alrmar : RtcV2Regs::Alrmr<alarm_a_on> {
        static constexpr Register reg{"ALRMAR", 0x40, 0x0000'0000, fields};
    };
    struct Alrmbr : RtcV2Regs::Alrmr<alarm_b_on> {
        static constexpr Register reg{"ALRMBR", 0x48, 0x0000'0000, fields};
    };
    struct Alrmassr : RtcV2Regs::Alrmssr<alarm_a_on> {
        static constexpr Register reg{"ALRMASSR", 0x44, 0x0000'0000, fields};
    };
    struct Alrmbssr : RtcV2Regs::Alrmssr<alarm_b_on> {
        static constexpr Register reg{"ALRMBSSR", 0x4C, 0x0000'0000, fields};
    };

    /// The flags (30.6.18), the same through the interrupt enables
    /// (30.6.19), and the ones that clear them (30.6.20).
    struct Sr {
        static constexpr Field alraf{"ALRAF", 0, 1, Access::r};
        static constexpr Field alrbf{"ALRBF", 1, 1, Access::r};
        static constexpr Field wutf{"WUTF", 2, 1, Access::r};
        static constexpr Field tsf{"TSF", 3, 1, Access::r};
        static constexpr Field tsovf{"TSOVF", 4, 1, Access::r};
        static constexpr Field itsf{"ITSF", 5, 1, Access::r};
        static constexpr Field fields[]{alraf, alrbf, wutf, tsf, tsovf, itsf};
        static constexpr Register reg{"SR", 0x50, 0x0000'0000, fields};
    };
    struct Misr {
        static constexpr Field alramf{"ALRAMF", 0, 1, Access::r};
        static constexpr Field alrbmf{"ALRBMF", 1, 1, Access::r};
        static constexpr Field wutmf{"WUTMF", 2, 1, Access::r};
        static constexpr Field tsmf{"TSMF", 3, 1, Access::r};
        static constexpr Field tsovmf{"TSOVMF", 4, 1, Access::r};
        static constexpr Field itsmf{"ITSMF", 5, 1, Access::r};
        static constexpr Field fields[]{alramf, alrbmf, wutmf, tsmf, tsovmf, itsmf};
        static constexpr Register reg{"MISR", 0x54, 0x0000'0000, fields};
    };
    struct Scr {
        static constexpr Field calraf{"CALRAF", 0, 1, Access::w};
        static constexpr Field calrbf{"CALRBF", 1, 1, Access::w};
        static constexpr Field cwutf{"CWUTF", 2, 1, Access::w};
        static constexpr Field ctsf{"CTSF", 3, 1, Access::w};
        static constexpr Field ctsovf{"CTSOVF", 4, 1, Access::w};
        static constexpr Field citsf{"CITSF", 5, 1, Access::w};
        static constexpr Field fields[]{calraf, calrbf, cwutf, ctsf, ctsovf, citsf};
        static constexpr Register reg{"SCR", 0x5C, 0x0000'0000, fields};
    };

    static constexpr Register registers[]{Tr::reg,     Dr::reg,       Ssr::reg,    Icsr::reg,     Prer::reg,
                                          Wutr::reg,   Cr::reg,       Wpr::reg,    Calr::reg,     Shiftr::reg,
                                          Tstr::reg,   Tsdr::reg,     Tsssr::reg,  Alrmar::reg,   Alrmassr::reg,
                                          Alrmbr::reg, Alrmbssr::reg, Sr::reg,     Misr::reg,     Scr::reg};
    static constexpr RegisterBlock block{"rtc_v3", 0x60, registers};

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
        Word RESERVED0[2];
        Word WPR;
        Word CALR;
        Word SHIFTR;
        Word TSTR;
        Word TSDR;
        Word TSSSR;
        Word RESERVED1;
        Word ALRMAR;
        Word ALRMASSR;
        Word ALRMBR;
        Word ALRMBSSR;
        Word SR;
        Word MISR;
        Word RESERVED2;
        Word SCR;
    };
};

static_assert(well_formed(RtcV3Regs::block));
static_assert(RtcV3Regs::alarm_a_on.offset == RtcV3Regs::Cr::reg.offset &&
              RtcV3Regs::alarm_a_on.mask == RtcV3Regs::Cr::alrae && RtcV3Regs::alarm_b_on.mask == RtcV3Regs::Cr::alrbe &&
              RtcV3Regs::wakeup_on.mask == RtcV3Regs::Cr::wute && RtcV3Regs::stamp_on.mask == RtcV3Regs::Cr::tse);
static_assert(offsetof(RtcV3Regs::Block<MmioWord>, WPR) == RtcV3Regs::Wpr::reg.offset &&
              offsetof(RtcV3Regs::Block<MmioWord>, ALRMAR) == RtcV3Regs::Alrmar::reg.offset &&
              offsetof(RtcV3Regs::Block<MmioWord>, SCR) == RtcV3Regs::Scr::reg.offset &&
              sizeof(RtcV3Regs::Block<MmioWord>) == RtcV3Regs::block.size,
              "the map and the description put a register at one offset");

} // namespace brio
