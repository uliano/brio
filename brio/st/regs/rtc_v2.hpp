/*
 * rtc_v2.hpp
 *
 * The registers of ST's real-time clock, version 2: a calendar in BCD with
 * its sub-seconds, two alarms, a wake-up timer, a timestamp, two ways to
 * trim the clock, and the tamper inputs and the backup registers inside
 * the same block. The STM32F4 carries it. This file is the description the
 * driver (brio/st/rtc_v2.hpp), the host's model (brio/host/sim_rtc_v2.hpp)
 * and the suite are written against, in the words of util/register.hpp.
 *
 * The source is the manual: RM0383 Rev 4 section 17.6 (STM32F411), read
 * against RM0090 section 26.6 (STM32F405 to F439) for what the smaller
 * parts lack: a second tamper input and a second pad for the first. The
 * device headers and the SVD files were compared with it field by field
 * (test/st_registers says how, and lists where one of them disagrees and
 * which source is right).
 *
 * Two rules of the manual are not of the kind a field can carry here,
 * because they are about a bit that must STAND or a sequence of keys: what
 * is writable in the initialization mode only (the calendar, the
 * prescalers, FMT, REFCKON, DCE, CALIBR), and the write protection that
 * WPR's two keys lift (17.3.5). The driver and the model state them. The
 * locks below are the other kind: a field that must be left alone while
 * the bit that uses it is set.
 */

#pragma once

#include <stddef.h>

#include "util/register.hpp"

namespace brio {

struct RtcV2Regs {
    /// The write protection covers every register but the flags, TAFCR and
    /// the backup registers (17.3.5).
    static constexpr bool key_covers_all = true;

    static constexpr Lock alarm_a_on{"ALRAE", 0x08, 1u << 8};
    static constexpr Lock alarm_b_on{"ALRBE", 0x08, 1u << 9};
    static constexpr Lock wakeup_on{"WUTE", 0x08, 1u << 10};
    static constexpr Lock stamp_on{"TSE", 0x08, 1u << 11};

    /// Time register (17.6.1), in BCD: the shadow of the calendar, or the
    /// calendar itself under CR.BYPSHAD.
    struct Tr {
        static constexpr Field su{"SU", 0, 4};
        static constexpr Field st{"ST", 4, 3};
        static constexpr Field mnu{"MNU", 8, 4};
        static constexpr Field mnt{"MNT", 12, 3};
        static constexpr Field hu{"HU", 16, 4};
        static constexpr Field ht{"HT", 20, 2};
        static constexpr Field pm{"PM", 22};
        static constexpr Field fields[]{su, st, mnu, mnt, hu, ht, pm};
        static constexpr Register reg{"TR", 0x00, 0x0000'0000, fields};
    };

    /// Date register (17.6.2), in BCD. The weekday is 1 (Monday) to 7; 0
    /// is forbidden.
    struct Dr {
        static constexpr Field du{"DU", 0, 4};
        static constexpr Field dt{"DT", 4, 2};
        static constexpr Field mu{"MU", 8, 4};
        static constexpr Field mt{"MT", 12};
        static constexpr Field wdu{"WDU", 13, 3};
        static constexpr Field yu{"YU", 16, 4};
        static constexpr Field yt{"YT", 20, 4};
        static constexpr Field fields[]{du, dt, mu, mt, wdu, yu, yt};
        static constexpr Register reg{"DR", 0x04, 0x0000'2101, fields};
    };

    /// Control register (17.6.3).
    struct Cr {
        static constexpr Field wucksel{"WUCKSEL", 0, 3, wakeup_on};  ///< RTCCLK / 16, 8, 4, 2; 10x ck_spre; 11x and 2^16 more
        static constexpr Field tsedge{"TSEDGE", 3, 1, stamp_on};     ///< 0 = rising, 1 = falling
        static constexpr Field refckon{"REFCKON", 4};
        static constexpr Field bypshad{"BYPSHAD", 5};
        static constexpr Field fmt{"FMT", 6};                        ///< 1 = AM/PM
        static constexpr Field dce{"DCE", 7};                        ///< the coarse calibration of CALIBR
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
        static constexpr Field osel{"OSEL", 21, 2};                  ///< alarm output: none, A, B, wake-up
        static constexpr Field coe{"COE", 23};
        static constexpr Field fields[]{wucksel, tsedge, refckon, bypshad, fmt,   dce,   alrae, alrbe,
                                        wute,    tse,    alraie,  alrbie,  wutie, tsie,  add1h, sub1h,
                                        bkp,     cosel,  pol,     osel,    coe};
        static constexpr Register reg{"CR", 0x08, 0x0000'0000, fields};
    };

    /// Initialization and status register (17.6.4). The bits from 8 up are
    /// outside the write protection.
    struct Isr {
        static constexpr Field alrawf{"ALRAWF", 0, 1, Access::r};
        static constexpr Field alrbwf{"ALRBWF", 1, 1, Access::r};
        static constexpr Field wutwf{"WUTWF", 2, 1, Access::r};
        static constexpr Field shpf{"SHPF", 3, 1, Access::r};
        static constexpr Field inits{"INITS", 4, 1, Access::r};      ///< the year is not 0
        static constexpr Field rsf{"RSF", 5, 1, Access::rc_w0};
        static constexpr Field initf{"INITF", 6, 1, Access::r};
        static constexpr Field init{"INIT", 7};
        static constexpr Field alraf{"ALRAF", 8, 1, Access::rc_w0};
        static constexpr Field alrbf{"ALRBF", 9, 1, Access::rc_w0};
        static constexpr Field wutf{"WUTF", 10, 1, Access::rc_w0};
        static constexpr Field tsf{"TSF", 11, 1, Access::rc_w0};
        static constexpr Field tsovf{"TSOVF", 12, 1, Access::rc_w0};
        static constexpr Field tamp1f{"TAMP1F", 13, 1, Access::rc_w0};
        static constexpr Field tamp2f{"TAMP2F", 14, 1, Access::rc_w0};
        static constexpr Field recalpf{"RECALPF", 16, 1, Access::r};
        static constexpr Field fields[]{alrawf, alrbwf, wutwf, shpf, inits, rsf,    initf,  init,
                                        alraf,  alrbf,  wutf,  tsf,  tsovf, tamp1f, tamp2f, recalpf};
        static constexpr Register reg{"ISR", 0x0C, 0x0000'0007, fields};
    };

    /// Prescaler register (17.6.5): ck_apre = RTCCLK / (PREDIV_A + 1),
    /// ck_spre = ck_apre / (PREDIV_S + 1). Written in two accesses.
    struct Prer {
        static constexpr Field prediv_s{"PREDIV_S", 0, 15};
        static constexpr Field prediv_a{"PREDIV_A", 16, 7};
        static constexpr Field fields[]{prediv_s, prediv_a};
        static constexpr Register reg{"PRER", 0x10, 0x007F'00FF, fields};
    };

    /// Wake-up timer's reload (17.6.6).
    struct Wutr {
        static constexpr Field wut{"WUT", 0, 16, wakeup_on};
        static constexpr Field fields[]{wut};
        static constexpr Register reg{"WUTR", 0x14, 0x0000'FFFF, fields};
    };

    /// Coarse calibration (17.6.7).
    struct Calibr {
        static constexpr Field dc{"DC", 0, 5};
        static constexpr Field dcs{"DCS", 7};                        ///< 0 = faster, 1 = slower
        static constexpr Field fields[]{dc, dcs};
        static constexpr Register reg{"CALIBR", 0x18, 0x0000'0000, fields};
    };

    /// The two alarms' date and time (17.6.8, 17.6.9), one layout, each
    /// under its own alarm's lock. MSK1 to MSK4 leave the seconds, the
    /// minutes, the hours and the day out of the comparison.
    template <const Lock& on>
    struct Alrmr {
        static constexpr Field su{"SU", 0, 4, on};
        static constexpr Field st{"ST", 4, 3, on};
        static constexpr Field msk1{"MSK1", 7, 1, on};
        static constexpr Field mnu{"MNU", 8, 4, on};
        static constexpr Field mnt{"MNT", 12, 3, on};
        static constexpr Field msk2{"MSK2", 15, 1, on};
        static constexpr Field hu{"HU", 16, 4, on};
        static constexpr Field ht{"HT", 20, 2, on};
        static constexpr Field pm{"PM", 22, 1, on};
        static constexpr Field msk3{"MSK3", 23, 1, on};
        static constexpr Field du{"DU", 24, 4, on};
        static constexpr Field dt{"DT", 28, 2, on};
        static constexpr Field wdsel{"WDSEL", 30, 1, on};            ///< DU is a weekday
        static constexpr Field msk4{"MSK4", 31, 1, on};
        static constexpr Field fields[]{su, st, msk1, mnu, mnt, msk2, hu, ht, pm, msk3, du, dt, wdsel, msk4};
    };
    struct Alrmar : Alrmr<alarm_a_on> {
        static constexpr Register reg{"ALRMAR", 0x1C, 0x0000'0000, fields};
    };
    struct Alrmbr : Alrmr<alarm_b_on> {
        static constexpr Register reg{"ALRMBR", 0x20, 0x0000'0000, fields};
    };

    /// Write protection register (17.6.10): 0xCA then 0x53 lift it, any
    /// other value puts it back.
    struct Wpr {
        static constexpr Field key{"KEY", 0, 8, Access::w};
        static constexpr Field fields[]{key};
        static constexpr Register reg{"WPR", 0x24, 0x0000'0000, fields};
    };

    /// Sub-second register (17.6.11): the synchronous prescaler's counter,
    /// going down from PREDIV_S.
    struct Ssr {
        static constexpr Field ss{"SS", 0, 16, Access::r};
        static constexpr Field fields[]{ss};
        static constexpr Register reg{"SSR", 0x28, 0x0000'0000, fields};
    };

    /// Shift control register (17.6.12).
    struct Shiftr {
        static constexpr Field subfs{"SUBFS", 0, 15, Access::w};
        static constexpr Field add1s{"ADD1S", 31, 1, Access::w};
        static constexpr Field fields[]{subfs, add1s};
        static constexpr Register reg{"SHIFTR", 0x2C, 0x0000'0000, fields};
    };

    /// The calendar at the first timestamp event (17.6.13 to 17.6.15): the
    /// same fields as TR and DR less the year, read only.
    struct Tstr {
        static constexpr Field su{"SU", 0, 4, Access::r};
        static constexpr Field st{"ST", 4, 3, Access::r};
        static constexpr Field mnu{"MNU", 8, 4, Access::r};
        static constexpr Field mnt{"MNT", 12, 3, Access::r};
        static constexpr Field hu{"HU", 16, 4, Access::r};
        static constexpr Field ht{"HT", 20, 2, Access::r};
        static constexpr Field pm{"PM", 22, 1, Access::r};
        static constexpr Field fields[]{su, st, mnu, mnt, hu, ht, pm};
        static constexpr Register reg{"TSTR", 0x30, 0x0000'0000, fields};
    };
    struct Tsdr {
        static constexpr Field du{"DU", 0, 4, Access::r};
        static constexpr Field dt{"DT", 4, 2, Access::r};
        static constexpr Field mu{"MU", 8, 4, Access::r};
        static constexpr Field mt{"MT", 12, 1, Access::r};
        static constexpr Field wdu{"WDU", 13, 3, Access::r};
        static constexpr Field fields[]{du, dt, mu, mt, wdu};
        static constexpr Register reg{"TSDR", 0x34, 0x0000'0000, fields};
    };
    struct Tsssr {
        static constexpr Field ss{"SS", 0, 16, Access::r};
        static constexpr Field fields[]{ss};
        static constexpr Register reg{"TSSSR", 0x38, 0x0000'0000, fields};
    };

    /// Smooth calibration (17.6.16).
    struct Calr {
        static constexpr Field calm{"CALM", 0, 9};                   ///< RTCCLK pulses left out of 2^20
        static constexpr Field calw16{"CALW16", 13};
        static constexpr Field calw8{"CALW8", 14};
        static constexpr Field calp{"CALP", 15};                     ///< a pulse more every 2^11
        static constexpr Field fields[]{calm, calw16, calw8, calp};
        static constexpr Register reg{"CALR", 0x3C, 0x0000'0000, fields};
    };

    /// Tamper and alternate function register (17.6.17). TAMP2E, TAMP2TRG
    /// and the second pads of TAMP1INSEL and TSINSEL are RM0090's; RM0383
    /// has them reserved.
    struct Tafcr {
        static constexpr Field tamp1e{"TAMP1E", 0};
        static constexpr Field tamp1trg{"TAMP1TRG", 1};
        static constexpr Field tampie{"TAMPIE", 2};
        static constexpr Field tamp2e{"TAMP2E", 3};
        static constexpr Field tamp2trg{"TAMP2TRG", 4};
        static constexpr Field tampts{"TAMPTS", 7};
        static constexpr Field tampfreq{"TAMPFREQ", 8, 3};           ///< a sample every RTCCLK / 2^(15 - n)
        static constexpr Field tampflt{"TAMPFLT", 11, 2};            ///< 0 = on an edge; 2, 4, 8 samples
        static constexpr Field tampprch{"TAMPPRCH", 13, 2};          ///< the pull-up before a sample: 1, 2, 4, 8 RTCCLK
        static constexpr Field tamppudis{"TAMPPUDIS", 15};
        static constexpr Field tamp1insel{"TAMP1INSEL", 16};
        static constexpr Field tsinsel{"TSINSEL", 17};
        static constexpr Field alarmouttype{"ALARMOUTTYPE", 18};     ///< 0 = open drain, 1 = push-pull
        static constexpr Field fields[]{tamp1e,  tamp1trg, tampie,    tamp2e,     tamp2trg, tampts,      tampfreq,
                                        tampflt, tampprch, tamppudis, tamp1insel, tsinsel,  alarmouttype};
        static constexpr Register reg{"TAFCR", 0x40, 0x0000'0000, fields};
    };

    /// The two alarms' sub-seconds (17.6.18, 17.6.19): the low MASKSS bits
    /// of SS are compared.
    template <const Lock& on>
    struct Alrmssr {
        static constexpr Field ss{"SS", 0, 15, on};
        static constexpr Field maskss{"MASKSS", 24, 4, on};
        static constexpr Field fields[]{ss, maskss};
    };
    struct Alrmassr : Alrmssr<alarm_a_on> {
        static constexpr Register reg{"ALRMASSR", 0x44, 0x0000'0000, fields};
    };
    struct Alrmbssr : Alrmssr<alarm_b_on> {
        static constexpr Register reg{"ALRMBSSR", 0x48, 0x0000'0000, fields};
    };

    /// The twenty backup registers (17.6.20).
    struct Bkpr {
        static constexpr Field bkp{"BKP", 0, 32};
        static constexpr Field fields[]{bkp};
        static constexpr Register reg{"BKPR", 0x50, 0x0000'0000, fields, Repeat{20, 0x04, 0}};
    };

    static constexpr Register registers[]{Tr::reg,     Dr::reg,       Cr::reg,       Isr::reg,  Prer::reg,
                                          Wutr::reg,   Calibr::reg,   Alrmar::reg,   Alrmbr::reg, Wpr::reg,
                                          Ssr::reg,    Shiftr::reg,   Tstr::reg,     Tsdr::reg, Tsssr::reg,
                                          Calr::reg,   Tafcr::reg,    Alrmassr::reg, Alrmbssr::reg, Bkpr::reg};
    static constexpr RegisterBlock block{"rtc_v2", 0xA0, registers};

    /// The block's map: `Word` is a memory-mapped register on a chip and a
    /// model's word on the host.
    template <typename Word>
    struct Block {
        Word TR;
        Word DR;
        Word CR;
        Word ISR;
        Word PRER;
        Word WUTR;
        Word CALIBR;
        Word ALRMAR;
        Word ALRMBR;
        Word WPR;
        Word SSR;
        Word SHIFTR;
        Word TSTR;
        Word TSDR;
        Word TSSSR;
        Word CALR;
        Word TAFCR;
        Word ALRMASSR;
        Word ALRMBSSR;
        Word RESERVED0;
        Word BKPR[20];
    };
};

static_assert(well_formed(RtcV2Regs::block));
static_assert(RtcV2Regs::alarm_a_on.mask == RtcV2Regs::Cr::alrae && RtcV2Regs::alarm_b_on.mask == RtcV2Regs::Cr::alrbe &&
              RtcV2Regs::wakeup_on.mask == RtcV2Regs::Cr::wute && RtcV2Regs::stamp_on.mask == RtcV2Regs::Cr::tse);
static_assert(offsetof(RtcV2Regs::Block<MmioWord>, WPR) == RtcV2Regs::Wpr::reg.offset &&
              offsetof(RtcV2Regs::Block<MmioWord>, CALR) == RtcV2Regs::Calr::reg.offset &&
              offsetof(RtcV2Regs::Block<MmioWord>, BKPR) == RtcV2Regs::Bkpr::reg.offset &&
              sizeof(RtcV2Regs::Block<MmioWord>) == RtcV2Regs::block.size,
              "the map and the description put a register at one offset");

} // namespace brio
