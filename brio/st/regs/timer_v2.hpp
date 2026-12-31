/*
 * timer_v2.hpp
 *
 * The registers of ST's timer, version 2: the STM32G4's and the STM32H5's.
 * It has all that version 3 has (brio/st/regs/timer_v3.hpp: read its
 * opening comment and that of timer_v1.hpp first), some of it at other
 * offsets, and what is described below is what it adds:
 *
 *   - dithering: four fractional bits under the reload and the compare
 *     values, spread over sixteen periods;
 *   - a fourth complementary output, and a dead time of its own for the
 *     falling edge;
 *   - eight more encoder modes, the encoder's index with its register, the
 *     flags of the index, of the direction and of the two encoder errors;
 *   - a pulse of a set width on a compare match;
 *   - the slave mode preloaded.
 *
 * TWO FIELDS ARE THE STM32H5'S ALONE: ECR.IBLK and DCR.DBSS are in RM0481
 * and are reserved in RM0440, so a chip's table says whether its timer
 * has them. The option register at 0x68 is a different field on each of
 * the two chips.
 *
 * The source is RM0481 Rev 5, section 43.6 (TIM1 and TIM8), with 44.5 for
 * the 32-bit widths and 47.8.19 for the option register, held against
 * RM0440 Rev 9, section 29.6, with 30.5 and 31.8.19.
 */

#pragma once

#include <stddef.h>

#include "st/regs/timer_v3.hpp"

namespace brio {

struct TimerV2Regs {
    static constexpr Lock counting{"CEN", 0x00, 1u << 0};
    static constexpr const Lock& slaved = TimerV3Regs::slaved;
    static constexpr const Lock& level1 = TimerV1Regs::level1;
    static constexpr const Lock& level2 = TimerV1Regs::level2;

    /// Control register 1 (43.6.1).
    struct Cr1 : TimerV3Regs::Cr1 {
        static constexpr Field dithen{"DITHEN", 12, 1, counting};
        static constexpr Field fields[]{cen, udis, urs, opm, dir, cms, arpe, ckd, uifremap, dithen};
        static constexpr Register reg{"CR1", 0x00, 0x0000, fields};
    };

    /// Control register 2 (43.6.2): MMS_3 is MMS[3].
    struct Cr2 : TimerV3Regs::Cr2 {
        static constexpr Field ois4n{"OIS4N", 15, 1, level1};
        static constexpr Field mms_3{"MMS_3", 25};
        static constexpr Field fields[]{ccpc, ccus,  ccds, mms,   ti1s, ois1, ois1n, ois2, ois2n,
                                        ois3, ois3n, ois4, ois4n, ois5, ois6, mms2,  mms_3};
        static constexpr Register reg{"CR2", 0x04, 0x0000, fields};
    };

    /// Slave mode control register (43.6.3).
    struct Smcr : TimerV3Regs::Smcr {
        static constexpr Field smspe{"SMSPE", 24};        ///< 1 = a written SMS waits for an event
        static constexpr Field smsps{"SMSPS", 25};        ///< the event: 0 = update, 1 = the encoder's index
        static constexpr Field fields[]{sms, occs, ts, msm, etf, etps, ece, etp, sms_3, ts_3, smspe, smsps};
        static constexpr Register reg{"SMCR", 0x08, 0x0000, fields};
    };

    /// DMA and interrupt enable register (43.6.4).
    struct Dier : TimerV3Regs::Dier {
        static constexpr Field idxie{"IDXIE", 20};
        static constexpr Field dirie{"DIRIE", 21};
        static constexpr Field ierrie{"IERRIE", 22};
        static constexpr Field terrie{"TERRIE", 23};
        static constexpr Field fields[]{uie,   cc1ie, cc2ie, cc3ie, cc4ie, comie, tie,   bie,    ude,   cc1de,
                                        cc2de, cc3de, cc4de, comde, tde,   idxie, dirie, ierrie, terrie};
        static constexpr Register reg{"DIER", 0x0C, 0x0000, fields};
    };

    /// Status register (43.6.5).
    struct Sr : TimerV3Regs::Sr {
        static constexpr Field idxf{"IDXF", 20, 1, Access::rc_w0};
        static constexpr Field dirf{"DIRF", 21, 1, Access::rc_w0};
        static constexpr Field ierrf{"IERRF", 22, 1, Access::rc_w0};
        static constexpr Field terrf{"TERRF", 23, 1, Access::rc_w0};
        static constexpr Field fields[]{uif,   cc1if, cc2if, cc3if, cc4if, comif, tif,  bif,  b2if,  cc1of,
                                        cc2of, cc3of, cc4of, sbif,  cc5if, cc6if, idxf, dirf, ierrf, terrf};
        static constexpr Register reg{"SR", 0x10, 0x0000, fields};
    };

    using Egr = TimerV3Regs::Egr;                         // 43.6.6
    using Ccmr1 = TimerV3Regs::Ccmr1;                     // 43.6.8
    using Ccmr1Input = TimerV3Regs::Ccmr1Input;           // 43.6.7
    using Ccmr2 = TimerV3Regs::Ccmr2;                     // 43.6.10
    using Ccmr2Input = TimerV3Regs::Ccmr2Input;           // 43.6.9

    /// Capture/compare enable register (43.6.11).
    struct Ccer : TimerV3Regs::Ccer {
        static constexpr Field cc4ne{"CC4NE", 14};
        static constexpr Field fields[]{cc1e,  cc1p,  cc1ne, cc1np, cc2e,  cc2p, cc2ne, cc2np, cc3e, cc3p,
                                        cc3ne, cc3np, cc4e,  cc4p,  cc4ne, cc4np, cc5e, cc5p,  cc6e, cc6p};
        static constexpr Register reg{"CCER", 0x20, 0x0000, fields};
    };

    using Cnt = TimerV3Regs::Cnt;                         // 43.6.12
    using CntRemapped = TimerV3Regs::CntRemapped;
    using Psc = TimerV3Regs::Psc;                         // 43.6.13
    using Arr = TimerV3Regs::Arr;                         // 43.6.14
    using Rcr = TimerV3Regs::Rcr;                         // 43.6.15
    using Ccr = TimerV3Regs::Ccr;                         // 43.6.16 to 43.6.19
    using Bdtr = TimerV3Regs::Bdtr;                       // 43.6.20

    /// Channels 5 and 6 (43.6.21 to 43.6.23), their compare values with
    /// the dithering's four bits.
    struct Ccr5 : TimerV3Regs::Ccr5 {
        static constexpr Field ccr5{"CCR5", 0, 20};
        static constexpr Field fields[]{ccr5, gc5c1, gc5c2, gc5c3};
        static constexpr Register reg{"CCR5", 0x48, 0x0000, fields};
    };
    struct Ccr6 {
        static constexpr Field ccr6{"CCR6", 0, 20};
        static constexpr Field fields[]{ccr6};
        static constexpr Register reg{"CCR6", 0x4C, 0x0000, fields};
    };
    struct Ccmr3 : TimerV3Regs::Ccmr3 {
        static constexpr Register reg{"CCMR3", 0x50, 0x0000, fields};
    };

    /// Dead-time register 2 (43.6.24): DTGF codes the falling edge's dead
    /// time as BDTR.DTG codes the rising edge's.
    struct Dtr2 {
        static constexpr Field dtgf{"DTGF", 0, 8, level1};
        static constexpr Field dtae{"DTAE", 16, 1, level1};   ///< 1 = the falling edge takes DTGF
        static constexpr Field dtpe{"DTPE", 17, 1, level1};   ///< 1 = both dead times wait for an update
        static constexpr Field fields[]{dtgf, dtae, dtpe};
        static constexpr Register reg{"DTR2", 0x54, 0x0000, fields};
    };

    /// Encoder control register (43.6.25), with the width of the pulse on
    /// compare: PW periods of the timer's clock << PWPRSC.
    struct Ecr {
        static constexpr Field ie{"IE", 0};
        static constexpr Field idir{"IDIR", 1, 2};
        static constexpr Field iblk{"IBLK", 3, 2};        ///< the STM32H5's alone
        static constexpr Field fidx{"FIDX", 5};
        static constexpr Field ipos{"IPOS", 6, 2};
        static constexpr Field pw{"PW", 16, 8};
        static constexpr Field pwprsc{"PWPRSC", 24, 3};
        static constexpr Field fields[]{ie, idir, iblk, fidx, ipos, pw, pwprsc};
        static constexpr Register reg{"ECR", 0x58, 0x0000, fields};
    };

    struct Tisel : TimerV3Regs::Tisel {                   // 43.6.26
        static constexpr Register reg{"TISEL", 0x5C, 0x0000, fields};
    };

    /// Alternate function registers (43.6.27, 43.6.28): eight comparator
    /// inputs to each break where version 3 has three.
    struct Af1 : TimerV3Regs::Af1 {
        static constexpr Field bkcmp4e{"BKCMP4E", 4, 1, level1};
        static constexpr Field bkcmp5e{"BKCMP5E", 5, 1, level1};
        static constexpr Field bkcmp6e{"BKCMP6E", 6, 1, level1};
        static constexpr Field bkcmp7e{"BKCMP7E", 7, 1, level1};
        static constexpr Field bkcmp8e{"BKCMP8E", 8, 1, level1};
        static constexpr Field bkcmp4p{"BKCMP4P", 13, 1, level1};
        static constexpr Field fields[]{bkine,   bkcmp1e, bkcmp2e, bkcmp3e, bkcmp4e, bkcmp5e, bkcmp6e, bkcmp7e,
                                        bkcmp8e, bkinp,   bkcmp1p, bkcmp2p, bkcmp3p, bkcmp4p, etrsel};
        static constexpr Register reg{"AF1", 0x60, 0x0001, fields};
    };
    struct Af2 : TimerV3Regs::Af2 {
        static constexpr Field bk2cmp4e{"BK2CMP4E", 4, 1, level1};
        static constexpr Field bk2cmp5e{"BK2CMP5E", 5, 1, level1};
        static constexpr Field bk2cmp6e{"BK2CMP6E", 6, 1, level1};
        static constexpr Field bk2cmp7e{"BK2CMP7E", 7, 1, level1};
        static constexpr Field bk2cmp8e{"BK2CMP8E", 8, 1, level1};
        static constexpr Field bk2cmp4p{"BK2CMP4P", 13, 1, level1};
        static constexpr Field ocrsel{"OCRSEL", 16, 3, level1};   ///< the OCREF clear's own input
        static constexpr Field fields[]{bk2ine,   bk2cmp1e, bk2cmp2e, bk2cmp3e, bk2cmp4e, bk2cmp5e, bk2cmp6e, bk2cmp7e,
                                        bk2cmp8e, bk2inp,   bk2cmp1p, bk2cmp2p, bk2cmp3p, bk2cmp4p, ocrsel};
        static constexpr Register reg{"AF2", 0x64, 0x0001, fields};
    };

    /// Option register 1: TIM17's on the STM32H5 (47.8.19), and, read as
    /// the STM32G4 has it, TIM16's and TIM17's (RM0440 31.8.19).
    struct Or1 {
        static constexpr Field rtcpreen{"RTCPREEN", 0, 2};
        static constexpr Field fields[]{rtcpreen};
        static constexpr Register reg{"OR1", 0x68, 0x0000, fields};
    };
    struct Or1G4 {
        static constexpr Field hse32en{"HSE32EN", 0};
        static constexpr Field fields[]{hse32en};
        static constexpr Register reg{"OR1", 0x68, 0x0000, fields, {}, "RM0440"};
    };

    /// DMA control register (43.6.29) and the burst's address (43.6.30).
    struct Dcr : TimerV3Regs::Dcr {
        static constexpr Field dbss{"DBSS", 16, 4};       ///< which request starts a burst; the STM32H5's alone
        static constexpr Field fields[]{dba, dbl, dbss};
        static constexpr Register reg{"DCR", 0x3DC, 0x0000, fields};
    };
    struct Dmar : TimerV3Regs::Dmar {
        static constexpr Register reg{"DMAR", 0x3E0, 0x0000, fields};
    };

    static constexpr Register registers[]{
        Cr1::reg,        Cr2::reg,  Smcr::reg, Dier::reg, Sr::reg,          Egr::reg,  Ccmr1::reg, Ccmr1Input::reg,
        Ccmr2::reg, Ccmr2Input::reg, Ccer::reg, Cnt::reg, CntRemapped::reg, Psc::reg,  Arr::reg,   Rcr::reg,
        Ccr::reg,        Bdtr::reg, Ccr5::reg, Ccr6::reg, Ccmr3::reg,       Dtr2::reg, Ecr::reg,   Tisel::reg,
        Af1::reg,        Af2::reg,  Or1::reg,  Or1G4::reg, Dcr::reg,        Dmar::reg};
    static constexpr RegisterBlock block{"timer_v2", 0x3E4, registers};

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
        Word CCR5;
        Word CCR6;
        Word CCMR3;
        Word DTR2;
        Word ECR;
        Word TISEL;
        Word AF1;
        Word AF2;
        Word OR1;
        Word reserved[220];
        Word DCR;
        Word DMAR;
    };
};

static_assert(well_formed(TimerV2Regs::block));
static_assert(offsetof(TimerV2Regs::Block<MmioWord>, BDTR) == TimerV2Regs::Bdtr::reg.offset &&
              offsetof(TimerV2Regs::Block<MmioWord>, CCMR3) == TimerV2Regs::Ccmr3::reg.offset &&
              offsetof(TimerV2Regs::Block<MmioWord>, ECR) == TimerV2Regs::Ecr::reg.offset &&
              offsetof(TimerV2Regs::Block<MmioWord>, OR1) == TimerV2Regs::Or1::reg.offset &&
              offsetof(TimerV2Regs::Block<MmioWord>, DCR) == TimerV2Regs::Dcr::reg.offset &&
              sizeof(TimerV2Regs::Block<MmioWord>) == TimerV2Regs::block.size,
              "the map and the description put a register at one offset");

} // namespace brio
