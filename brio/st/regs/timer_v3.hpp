/*
 * timer_v3.hpp
 *
 * The registers of ST's timer, version 3: the STM32G0's. It is version 1
 * (brio/st/regs/timer_v1.hpp, whose opening comment holds here too) with
 * what its later chapter adds, and every register and field below is one
 * of those additions; the rest is taken from version 1 by name:
 *
 *   - channels 5 and 6, outputs without a pad, in CCMR3, CCR5 and CCR6;
 *   - a fourth mode bit on every channel and on the slave controller, two
 *     more bits of trigger selection;
 *   - a second break input, filters on both, and the bidirectional break;
 *   - a second trigger output, for the converters;
 *   - the update flag copied in the counter's bit 31;
 *   - the multiplexers in front of the timer: AF1, AF2 and TISEL.
 *
 * The source is RM0444 Rev 6, section 21.4 (TIM1), with 22.4 for the
 * 32-bit widths of TIM2. The option register at 0x50 selects the source of
 * the OCREF clear on TIM1 to TIM4 (21.4.23, 22.4.22 to 22.4.24).
 */

#pragma once

#include <stddef.h>

#include "st/regs/timer_v1.hpp"

namespace brio {

struct TimerV3Regs {
    static constexpr Lock slaved{"SMS", 0x08, (1u << 16) | (7u << 0)};
    static constexpr const Lock& level1 = TimerV1Regs::level1;
    static constexpr const Lock& level2 = TimerV1Regs::level2;

    /// Control register 1 (21.4.1).
    struct Cr1 : TimerV1Regs::Cr1 {
        static constexpr Field uifremap{"UIFREMAP", 11};  ///< 1 = CNT's bit 31 reads as UIF
        static constexpr Field fields[]{cen, udis, urs, opm, dir, cms, arpe, ckd, uifremap};
        static constexpr Register reg{"CR1", 0x00, 0x0000, fields};
    };

    /// Control register 2 (21.4.2).
    struct Cr2 : TimerV1Regs::Cr2 {
        static constexpr Field ois5{"OIS5", 16, 1, level1};
        static constexpr Field ois6{"OIS6", 18, 1, level1};
        static constexpr Field mms2{"MMS2", 20, 4};       ///< what goes out on TRGO2
        static constexpr Field fields[]{ccpc, ccus,  ccds, mms,   ti1s, ois1, ois1n, ois2,
                                        ois2n, ois3, ois3n, ois4, ois5, ois6, mms2};
        static constexpr Register reg{"CR2", 0x04, 0x0000, fields};
    };

    /// Slave mode control register (21.4.3). SMS and TS are each two
    /// fields: SMS_3 is SMS[3], TS_3 is TS[4:3].
    struct Smcr : TimerV1Regs::Smcr {
        static constexpr Field occs{"OCCS", 3};           ///< the OCREF clear: 0 = its own input, 1 = ETRF
        static constexpr Field ts{"TS", 4, 3, slaved};
        static constexpr Field sms_3{"SMS_3", 16};
        static constexpr Field ts_3{"TS_3", 20, 2, slaved};
        static constexpr Field fields[]{sms, occs, ts, msm, etf, etps, ece, etp, sms_3, ts_3};
        static constexpr Register reg{"SMCR", 0x08, 0x0000, fields};
    };

    using Dier = TimerV1Regs::Dier;                       // 21.4.4

    /// Status register (21.4.5).
    struct Sr : TimerV1Regs::Sr {
        static constexpr Field b2if{"B2IF", 8, 1, Access::rc_w0};
        static constexpr Field sbif{"SBIF", 13, 1, Access::rc_w0};
        static constexpr Field cc5if{"CC5IF", 16, 1, Access::rc_w0};
        static constexpr Field cc6if{"CC6IF", 17, 1, Access::rc_w0};
        static constexpr Field fields[]{uif,  cc1if, cc2if, cc3if, cc4if, comif, tif,   bif,
                                        b2if, cc1of, cc2of, cc3of, cc4of, sbif,  cc5if, cc6if};
        static constexpr Register reg{"SR", 0x10, 0x0000, fields};
    };

    /// Event generation register (21.4.6).
    struct Egr : TimerV1Regs::Egr {
        static constexpr Field b2g{"B2G", 8, 1, Access::w};
        static constexpr Field fields[]{ug, cc1g, cc2g, cc3g, cc4g, comg, tg, bg, b2g};
        static constexpr Register reg{"EGR", 0x14, 0x0000, fields};
    };

    /// Capture/compare mode registers (21.4.7 to 21.4.10): OCxM_3 is
    /// OCxM[3].
    struct Ccmr1 : TimerV1Regs::Ccmr1 {
        static constexpr Field oc1m_3{"OC1M_3", 16};
        static constexpr Field oc2m_3{"OC2M_3", 24};
        static constexpr Field fields[]{cc1s,  oc1fe, oc1pe, oc1m,  oc1ce,  cc2s,
                                        oc2fe, oc2pe, oc2m,  oc2ce, oc1m_3, oc2m_3};
        static constexpr Register reg{"CCMR1", 0x18, 0x0000, fields};
    };
    using Ccmr1Input = TimerV1Regs::Ccmr1Input;
    struct Ccmr2 : TimerV1Regs::Ccmr2 {
        static constexpr Field oc3m_3{"OC3M_3", 16};
        static constexpr Field oc4m_3{"OC4M_3", 24};
        static constexpr Field fields[]{cc3s,  oc3fe, oc3pe, oc3m,  oc3ce,  cc4s,
                                        oc4fe, oc4pe, oc4m,  oc4ce, oc3m_3, oc4m_3};
        static constexpr Register reg{"CCMR2", 0x1C, 0x0000, fields};
    };
    using Ccmr2Input = TimerV1Regs::Ccmr2Input;

    /// Capture/compare enable register (21.4.11).
    struct Ccer : TimerV1Regs::Ccer {
        static constexpr Field cc5e{"CC5E", 16};
        static constexpr Field cc5p{"CC5P", 17, 1, level2};
        static constexpr Field cc6e{"CC6E", 20};
        static constexpr Field cc6p{"CC6P", 21, 1, level2};
        static constexpr Field fields[]{cc1e,  cc1p,  cc1ne, cc1np, cc2e, cc2p,  cc2ne, cc2np, cc3e, cc3p,
                                        cc3ne, cc3np, cc4e,  cc4p,  cc4np, cc5e, cc5p,  cc6e,  cc6p};
        static constexpr Register reg{"CCER", 0x20, 0x0000, fields};
    };

    using Cnt = TimerV1Regs::Cnt;                         // 21.4.12
    /// The counter while CR1.UIFREMAP is set (21.4.12, 22.4.13): bit 31 is
    /// the update flag, read in one access with the count.
    struct CntRemapped {
        static constexpr Field cnt{"CNT", 0, 31};
        static constexpr Field uifcpy{"UIFCPY", 31, 1, Access::r};
        static constexpr Field fields[]{cnt, uifcpy};
        static constexpr Register reg{"CNT", 0x24, 0x0000, fields, {}, "remapped"};
    };
    using Psc = TimerV1Regs::Psc;                         // 21.4.13
    using Arr = TimerV1Regs::Arr;                         // 21.4.14

    /// Repetition counter register (21.4.15).
    struct Rcr {
        static constexpr Field rep{"REP", 0, 16};
        static constexpr Field fields[]{rep};
        static constexpr Register reg{"RCR", 0x30, 0x0000, fields};
    };

    using Ccr = TimerV1Regs::Ccr;                         // 21.4.16 to 21.4.19

    /// Break and dead-time register (21.4.20). BKDSRM and BK2DSRM are set
    /// by software and cleared by the block once no break source is active.
    struct Bdtr : TimerV1Regs::Bdtr {
        static constexpr Field bkf{"BKF", 16, 4, level1};
        static constexpr Field bk2f{"BK2F", 20, 4, level1};
        static constexpr Field bk2e{"BK2E", 24, 1, level1};
        static constexpr Field bk2p{"BK2P", 25, 1, level1};
        static constexpr Field bkdsrm{"BKDSRM", 26, 1, Access::rs};
        static constexpr Field bk2dsrm{"BK2DSRM", 27, 1, Access::rs};
        static constexpr Field bkbid{"BKBID", 28, 1, level1};
        static constexpr Field bk2bid{"BK2BID", 29, 1, level1};
        static constexpr Field fields[]{dtg, lock, ossi, ossr, bke,    bkp,     aoe,   moe,
                                        bkf, bk2f, bk2e, bk2p, bkdsrm, bk2dsrm, bkbid, bk2bid};
        static constexpr Register reg{"BDTR", 0x44, 0x0000, fields};
    };

    using Dcr = TimerV1Regs::Dcr;                         // 21.4.21
    using Dmar = TimerV1Regs::Dmar;                       // 21.4.22

    /// Option register 1 (21.4.23): the comparator that clears OCREF.
    struct Or1 {
        static constexpr Field ocref_clr{"OCREF_CLR", 0, 2};
        static constexpr Field fields[]{ocref_clr};
        static constexpr Register reg{"OR1", 0x50, 0x0000, fields};
    };

    /// Channels 5 and 6 (21.4.24 to 21.4.26). GC5Cx: channel x's reference
    /// is ANDed with channel 5's.
    struct Ccmr3 {
        static constexpr Field oc5fe{"OC5FE", 2};
        static constexpr Field oc5pe{"OC5PE", 3};
        static constexpr Field oc5m{"OC5M", 4, 3};
        static constexpr Field oc5ce{"OC5CE", 7};
        static constexpr Field oc6fe{"OC6FE", 10};
        static constexpr Field oc6pe{"OC6PE", 11};
        static constexpr Field oc6m{"OC6M", 12, 3};
        static constexpr Field oc6ce{"OC6CE", 15};
        static constexpr Field oc5m_3{"OC5M_3", 16};
        static constexpr Field oc6m_3{"OC6M_3", 24};
        static constexpr Field fields[]{oc5fe, oc5pe, oc5m, oc5ce, oc6fe, oc6pe, oc6m, oc6ce, oc5m_3, oc6m_3};
        static constexpr Register reg{"CCMR3", 0x54, 0x0000, fields};
    };
    struct Ccr5 {
        static constexpr Field ccr5{"CCR5", 0, 16};
        static constexpr Field gc5c1{"GC5C1", 29};
        static constexpr Field gc5c2{"GC5C2", 30};
        static constexpr Field gc5c3{"GC5C3", 31};
        static constexpr Field fields[]{ccr5, gc5c1, gc5c2, gc5c3};
        static constexpr Register reg{"CCR5", 0x58, 0x0000, fields};
    };
    struct Ccr6 {
        static constexpr Field ccr6{"CCR6", 0, 16};
        static constexpr Field fields[]{ccr6};
        static constexpr Register reg{"CCR6", 0x5C, 0x0000, fields};
    };

    /// Alternate function option registers (21.4.27, 21.4.28): the sources
    /// of the external trigger and of the two breaks. The reset value is
    /// that of a timer with a break: the BKIN pad connected.
    struct Af1 {
        static constexpr Field bkine{"BKINE", 0, 1, level1};
        static constexpr Field bkcmp1e{"BKCMP1E", 1, 1, level1};
        static constexpr Field bkcmp2e{"BKCMP2E", 2, 1, level1};
        static constexpr Field bkcmp3e{"BKCMP3E", 3, 1, level1};
        static constexpr Field bkinp{"BKINP", 9, 1, level1};
        static constexpr Field bkcmp1p{"BKCMP1P", 10, 1, level1};
        static constexpr Field bkcmp2p{"BKCMP2P", 11, 1, level1};
        static constexpr Field bkcmp3p{"BKCMP3P", 12, 1, level1};
        static constexpr Field etrsel{"ETRSEL", 14, 4, level1};
        static constexpr Field fields[]{bkine,   bkcmp1e, bkcmp2e, bkcmp3e, bkinp,
                                        bkcmp1p, bkcmp2p, bkcmp3p, etrsel};
        static constexpr Register reg{"AF1", 0x60, 0x0001, fields};
    };
    struct Af2 {
        static constexpr Field bk2ine{"BK2INE", 0, 1, level1};
        static constexpr Field bk2cmp1e{"BK2CMP1E", 1, 1, level1};
        static constexpr Field bk2cmp2e{"BK2CMP2E", 2, 1, level1};
        static constexpr Field bk2cmp3e{"BK2CMP3E", 3, 1, level1};
        static constexpr Field bk2inp{"BK2INP", 9, 1, level1};
        static constexpr Field bk2cmp1p{"BK2CMP1P", 10, 1, level1};
        static constexpr Field bk2cmp2p{"BK2CMP2P", 11, 1, level1};
        static constexpr Field bk2cmp3p{"BK2CMP3P", 12, 1, level1};
        static constexpr Field fields[]{bk2ine, bk2cmp1e, bk2cmp2e, bk2cmp3e, bk2inp, bk2cmp1p, bk2cmp2p, bk2cmp3p};
        static constexpr Register reg{"AF2", 0x64, 0x0001, fields};
    };

    /// Timer input selection register (21.4.29): which of up to 16 signals
    /// each input is. 0 is the pad.
    struct Tisel {
        static constexpr Field ti1sel{"TI1SEL", 0, 4};
        static constexpr Field ti2sel{"TI2SEL", 8, 4};
        static constexpr Field ti3sel{"TI3SEL", 16, 4};
        static constexpr Field ti4sel{"TI4SEL", 24, 4};
        static constexpr Field fields[]{ti1sel, ti2sel, ti3sel, ti4sel};
        static constexpr Register reg{"TISEL", 0x68, 0x0000, fields};
    };

    static constexpr Register registers[]{
        Cr1::reg,   Cr2::reg,        Smcr::reg, Dier::reg, Sr::reg,          Egr::reg,   Ccmr1::reg, Ccmr1Input::reg,
        Ccmr2::reg, Ccmr2Input::reg, Ccer::reg, Cnt::reg,  CntRemapped::reg, Psc::reg,   Arr::reg,   Rcr::reg,
        Ccr::reg,   Bdtr::reg,       Dcr::reg,  Dmar::reg, Or1::reg,         Ccmr3::reg, Ccr5::reg,  Ccr6::reg,
        Af1::reg,   Af2::reg,        Tisel::reg};
    static constexpr RegisterBlock block{"timer_v3", 0x6C, registers};

    /// The block's map: `Word` is a memory-mapped register on a chip and a
    /// model's word on the host.
    template <typename Word>
    struct Block {
        Word CR1;
        Word CR2;
        Word SMCR;
        Word DIER;
        Word SR;
        Word EGR;
        Word CCMR1;
        Word CCMR2;
        Word CCER;
        Word CNT;
        Word PSC;
        Word ARR;
        Word RCR;
        Word CCR[4];
        Word BDTR;
        Word DCR;
        Word DMAR;
        Word OR1;
        Word CCMR3;
        Word CCR5;
        Word CCR6;
        Word AF1;
        Word AF2;
        Word TISEL;
    };
};

static_assert(well_formed(TimerV3Regs::block));
static_assert(TimerV3Regs::slaved.mask == (TimerV3Regs::Smcr::sms | TimerV3Regs::Smcr::sms_3));
static_assert(offsetof(TimerV3Regs::Block<MmioWord>, BDTR) == TimerV3Regs::Bdtr::reg.offset &&
              offsetof(TimerV3Regs::Block<MmioWord>, CCMR3) == TimerV3Regs::Ccmr3::reg.offset &&
              offsetof(TimerV3Regs::Block<MmioWord>, AF1) == TimerV3Regs::Af1::reg.offset &&
              offsetof(TimerV3Regs::Block<MmioWord>, TISEL) == TimerV3Regs::Tisel::reg.offset &&
              sizeof(TimerV3Regs::Block<MmioWord>) == TimerV3Regs::block.size,
              "the map and the description put a register at one offset");

} // namespace brio
