/*
 * timer_v1.hpp
 *
 * The registers of ST's timer, version 1: the STM32F4's. This file is the
 * description the driver (brio/st/timer_v1.hpp), the host's model
 * (brio/host/sim_timer_v1.hpp) and the bench suite are written against, in
 * the words of util/register.hpp.
 *
 * ONE DESCRIPTION FOR EVERY SIZE. A chip carries the block in several
 * sizes, from the advanced-control timer to the basic one, and a smaller
 * timer is the same map with registers and fields missing at the places
 * the larger one has them. What is described is the largest: the registers
 * of TIM1 and TIM8, and the 32-bit counter, reload and compare registers of
 * TIM2 and TIM5. Which instance has what is the chip's table
 * (brio/stm32f4/tim.hpp), and what an instance lacks reads as zero.
 *
 * The source is RM0090 Rev 22, section 17.4 (TIM1 and TIM8), with 18.4.10
 * to 18.4.18 for the 32-bit widths and the option registers of 18.4.19,
 * 18.4.20 and 19.5.11. The device headers and the SVD files of the family
 * were compared with it field by field (test/st_registers says how, and
 * lists where one of them disagrees and which source is right).
 *
 * A field that is not contiguous is two fields here, as the manual draws
 * it. A capture/compare mode register has two readings, one for a channel
 * that is an output and one for a channel that is an input: the first is
 * the register, the second its view "input".
 *
 * The locks are the manual's notes. `level1` and `level2` stand for the
 * write protection of BDTR.LOCK (17.4.18): a field "can not be modified as
 * long as LOCK level 1" or 2 "has been programmed". Two protections a
 * description cannot say are the model's: level 3 (OCxM and OCxPE of a
 * channel that is an output), and LOCK itself, written once after a reset.
 * `slaved` is the note on TS: changed only while SMS is 0 (17.4.3).
 */

#pragma once

#include <stddef.h>

#include "util/register.hpp"

namespace brio {

struct TimerV1Regs {
    static constexpr Lock slaved{"SMS", 0x08, 7u << 0};
    static constexpr Lock level1{"LOCK (level 1)", 0x44, 3u << 8};
    static constexpr Lock level2{"LOCK (level 2)", 0x44, 2u << 8};
    static constexpr Lock channel1_on{"CC1E", 0x20, 1u << 0};
    static constexpr Lock channel2_on{"CC2E", 0x20, 1u << 4};
    static constexpr Lock channel3_on{"CC3E", 0x20, 1u << 8};
    static constexpr Lock channel4_on{"CC4E", 0x20, 1u << 12};

    /// Control register 1 (17.4.1). DIR is read only in a centre-aligned
    /// mode and in an encoder mode.
    struct Cr1 {
        static constexpr Field cen{"CEN", 0};
        static constexpr Field udis{"UDIS", 1};           ///< 1 = no update event, the shadows keep their values
        static constexpr Field urs{"URS", 2};             ///< 1 = only an overflow or underflow raises UIF
        static constexpr Field opm{"OPM", 3};             ///< 1 = the next update event clears CEN
        static constexpr Field dir{"DIR", 4};             ///< 1 = down
        static constexpr Field cms{"CMS", 5, 2};          ///< 0 = edge-aligned; not left 0 while CEN stands
        static constexpr Field arpe{"ARPE", 7};
        static constexpr Field ckd{"CKD", 8, 2};          ///< tDTS = the timer's clock period << CKD; 3 is reserved
        static constexpr Field fields[]{cen, udis, urs, opm, dir, cms, arpe, ckd};
        static constexpr Register reg{"CR1", 0x00, 0x0000, fields};
    };

    /// Control register 2 (17.4.2).
    struct Cr2 {
        static constexpr Field ccpc{"CCPC", 0};           ///< 1 = CCxE, CCxNE and OCxM wait for a commutation event
        static constexpr Field ccus{"CCUS", 2};           ///< 1 = a TRGI edge commutates too
        static constexpr Field ccds{"CCDS", 3};           ///< 1 = the channels' DMA requests come at the update
        static constexpr Field mms{"MMS", 4, 3};          ///< what goes out on TRGO
        static constexpr Field ti1s{"TI1S", 7};           ///< 1 = TI1 is CH1 xor CH2 xor CH3
        static constexpr Field ois1{"OIS1", 8, 1, level1};
        static constexpr Field ois1n{"OIS1N", 9, 1, level1};
        static constexpr Field ois2{"OIS2", 10, 1, level1};
        static constexpr Field ois2n{"OIS2N", 11, 1, level1};
        static constexpr Field ois3{"OIS3", 12, 1, level1};
        static constexpr Field ois3n{"OIS3N", 13, 1, level1};
        static constexpr Field ois4{"OIS4", 14, 1, level1};
        static constexpr Field fields[]{ccpc, ccus, ccds, mms, ti1s, ois1, ois1n, ois2, ois2n, ois3, ois3n, ois4};
        static constexpr Register reg{"CR2", 0x04, 0x0000, fields};
    };

    /// Slave mode control register (17.4.3).
    struct Smcr {
        static constexpr Field sms{"SMS", 0, 3};
        static constexpr Field ts{"TS", 4, 3, slaved};
        static constexpr Field msm{"MSM", 7};
        static constexpr Field etf{"ETF", 8, 4};
        static constexpr Field etps{"ETPS", 12, 2};       ///< the external trigger is divided by 1 << ETPS
        static constexpr Field ece{"ECE", 14};            ///< 1 = external clock mode 2
        static constexpr Field etp{"ETP", 15};
        static constexpr Field fields[]{sms, ts, msm, etf, etps, ece, etp};
        static constexpr Register reg{"SMCR", 0x08, 0x0000, fields};
    };

    /// DMA and interrupt enable register (17.4.4).
    struct Dier {
        static constexpr Field uie{"UIE", 0};
        static constexpr Field cc1ie{"CC1IE", 1};
        static constexpr Field cc2ie{"CC2IE", 2};
        static constexpr Field cc3ie{"CC3IE", 3};
        static constexpr Field cc4ie{"CC4IE", 4};
        static constexpr Field comie{"COMIE", 5};
        static constexpr Field tie{"TIE", 6};
        static constexpr Field bie{"BIE", 7};
        static constexpr Field ude{"UDE", 8};
        static constexpr Field cc1de{"CC1DE", 9};
        static constexpr Field cc2de{"CC2DE", 10};
        static constexpr Field cc3de{"CC3DE", 11};
        static constexpr Field cc4de{"CC4DE", 12};
        static constexpr Field comde{"COMDE", 13};
        static constexpr Field tde{"TDE", 14};
        static constexpr Field fields[]{uie, cc1ie, cc2ie, cc3ie, cc4ie, comie, tie,  bie,
                                        ude, cc1de, cc2de, cc3de, cc4de, comde, tde};
        static constexpr Register reg{"DIER", 0x0C, 0x0000, fields};
    };

    /// Status register (17.4.5): every flag is cleared by writing it 0,
    /// and writing 1 changes nothing. Reading CCRx clears CCxIF of a
    /// channel that is an input.
    struct Sr {
        static constexpr Field uif{"UIF", 0, 1, Access::rc_w0};
        static constexpr Field cc1if{"CC1IF", 1, 1, Access::rc_w0};
        static constexpr Field cc2if{"CC2IF", 2, 1, Access::rc_w0};
        static constexpr Field cc3if{"CC3IF", 3, 1, Access::rc_w0};
        static constexpr Field cc4if{"CC4IF", 4, 1, Access::rc_w0};
        static constexpr Field comif{"COMIF", 5, 1, Access::rc_w0};
        static constexpr Field tif{"TIF", 6, 1, Access::rc_w0};
        static constexpr Field bif{"BIF", 7, 1, Access::rc_w0};
        static constexpr Field cc1of{"CC1OF", 9, 1, Access::rc_w0};
        static constexpr Field cc2of{"CC2OF", 10, 1, Access::rc_w0};
        static constexpr Field cc3of{"CC3OF", 11, 1, Access::rc_w0};
        static constexpr Field cc4of{"CC4OF", 12, 1, Access::rc_w0};
        static constexpr Field fields[]{uif, cc1if, cc2if, cc3if, cc4if, comif, tif, bif, cc1of, cc2of, cc3of, cc4of};
        static constexpr Register reg{"SR", 0x10, 0x0000, fields};
    };

    /// Event generation register (17.4.6).
    struct Egr {
        static constexpr Field ug{"UG", 0, 1, Access::w};
        static constexpr Field cc1g{"CC1G", 1, 1, Access::w};
        static constexpr Field cc2g{"CC2G", 2, 1, Access::w};
        static constexpr Field cc3g{"CC3G", 3, 1, Access::w};
        static constexpr Field cc4g{"CC4G", 4, 1, Access::w};
        static constexpr Field comg{"COMG", 5, 1, Access::w};
        static constexpr Field tg{"TG", 6, 1, Access::w};
        static constexpr Field bg{"BG", 7, 1, Access::w};
        static constexpr Field fields[]{ug, cc1g, cc2g, cc3g, cc4g, comg, tg, bg};
        static constexpr Register reg{"EGR", 0x14, 0x0000, fields};
    };

    /// Capture/compare mode registers 1 and 2 (17.4.7, 17.4.8), a byte per
    /// channel. CCxS says what the channel is (0 an output) and is
    /// written only while the channel is off.
    struct Ccmr1 {
        static constexpr Field cc1s{"CC1S", 0, 2, channel1_on};
        static constexpr Field oc1fe{"OC1FE", 2};
        static constexpr Field oc1pe{"OC1PE", 3};
        static constexpr Field oc1m{"OC1M", 4, 3};
        static constexpr Field oc1ce{"OC1CE", 7};
        static constexpr Field cc2s{"CC2S", 8, 2, channel2_on};
        static constexpr Field oc2fe{"OC2FE", 10};
        static constexpr Field oc2pe{"OC2PE", 11};
        static constexpr Field oc2m{"OC2M", 12, 3};
        static constexpr Field oc2ce{"OC2CE", 15};
        static constexpr Field fields[]{cc1s, oc1fe, oc1pe, oc1m, oc1ce, cc2s, oc2fe, oc2pe, oc2m, oc2ce};
        static constexpr Register reg{"CCMR1", 0x18, 0x0000, fields};
    };
    struct Ccmr1Input {
        static constexpr Field cc1s = Ccmr1::cc1s;
        static constexpr Field ic1psc{"IC1PSC", 2, 2};    ///< a capture every 1 << IC1PSC edges
        static constexpr Field ic1f{"IC1F", 4, 4};
        static constexpr Field cc2s = Ccmr1::cc2s;
        static constexpr Field ic2psc{"IC2PSC", 10, 2};
        static constexpr Field ic2f{"IC2F", 12, 4};
        static constexpr Field fields[]{cc1s, ic1psc, ic1f, cc2s, ic2psc, ic2f};
        static constexpr Register reg{"CCMR1", 0x18, 0x0000, fields, {}, "input"};
    };
    struct Ccmr2 {
        static constexpr Field cc3s{"CC3S", 0, 2, channel3_on};
        static constexpr Field oc3fe{"OC3FE", 2};
        static constexpr Field oc3pe{"OC3PE", 3};
        static constexpr Field oc3m{"OC3M", 4, 3};
        static constexpr Field oc3ce{"OC3CE", 7};
        static constexpr Field cc4s{"CC4S", 8, 2, channel4_on};
        static constexpr Field oc4fe{"OC4FE", 10};
        static constexpr Field oc4pe{"OC4PE", 11};
        static constexpr Field oc4m{"OC4M", 12, 3};
        static constexpr Field oc4ce{"OC4CE", 15};
        static constexpr Field fields[]{cc3s, oc3fe, oc3pe, oc3m, oc3ce, cc4s, oc4fe, oc4pe, oc4m, oc4ce};
        static constexpr Register reg{"CCMR2", 0x1C, 0x0000, fields};
    };
    struct Ccmr2Input {
        static constexpr Field cc3s = Ccmr2::cc3s;
        static constexpr Field ic3psc{"IC3PSC", 2, 2};
        static constexpr Field ic3f{"IC3F", 4, 4};
        static constexpr Field cc4s = Ccmr2::cc4s;
        static constexpr Field ic4psc{"IC4PSC", 10, 2};
        static constexpr Field ic4f{"IC4F", 12, 4};
        static constexpr Field fields[]{cc3s, ic3psc, ic3f, cc4s, ic4psc, ic4f};
        static constexpr Register reg{"CCMR2", 0x1C, 0x0000, fields, {}, "input"};
    };

    /// Capture/compare enable register (17.4.9), four bits per channel.
    /// On an input CCxP and CCxNP together name the edge.
    struct Ccer {
        static constexpr Field cc1e{"CC1E", 0};
        static constexpr Field cc1p{"CC1P", 1, 1, level2};
        static constexpr Field cc1ne{"CC1NE", 2};
        static constexpr Field cc1np{"CC1NP", 3, 1, level2};
        static constexpr Field cc2e{"CC2E", 4};
        static constexpr Field cc2p{"CC2P", 5, 1, level2};
        static constexpr Field cc2ne{"CC2NE", 6};
        static constexpr Field cc2np{"CC2NP", 7, 1, level2};
        static constexpr Field cc3e{"CC3E", 8};
        static constexpr Field cc3p{"CC3P", 9, 1, level2};
        static constexpr Field cc3ne{"CC3NE", 10};
        static constexpr Field cc3np{"CC3NP", 11, 1, level2};
        static constexpr Field cc4e{"CC4E", 12};
        static constexpr Field cc4p{"CC4P", 13, 1, level2};
        static constexpr Field cc4np{"CC4NP", 15, 1, level2};
        static constexpr Field fields[]{cc1e, cc1p, cc1ne, cc1np, cc2e, cc2p, cc2ne, cc2np,
                                        cc3e, cc3p, cc3ne, cc3np, cc4e, cc4p, cc4np};
        static constexpr Register reg{"CCER", 0x20, 0x0000, fields};
    };

    /// Counter, prescaler and auto-reload (17.4.10 to 17.4.12; the 32-bit
    /// widths 18.4.10 and 18.4.12). The counter is stopped while the
    /// reload is 0. A 16-bit timer has the low half of each.
    struct Cnt {
        static constexpr Field cnt{"CNT", 0, 32};
        static constexpr Field fields[]{cnt};
        static constexpr Register reg{"CNT", 0x24, 0x0000, fields};
    };
    struct Psc {
        static constexpr Field psc{"PSC", 0, 16};         ///< the counter's clock is the timer's / (PSC + 1)
        static constexpr Field fields[]{psc};
        static constexpr Register reg{"PSC", 0x28, 0x0000, fields};
    };
    struct Arr {
        static constexpr Field arr{"ARR", 0, 32};
        static constexpr Field fields[]{arr};
        static constexpr Register reg{"ARR", 0x2C, 0xFFFF'FFFF, fields};
    };

    /// Repetition counter register (17.4.13).
    struct Rcr {
        static constexpr Field rep{"REP", 0, 8};
        static constexpr Field fields[]{rep};
        static constexpr Register reg{"RCR", 0x30, 0x0000, fields};
    };

    /// Capture/compare registers 1 to 4 (17.4.14 to 17.4.17; the 32-bit
    /// width 18.4.13). Read only while the channel is an input.
    struct Ccr {
        static constexpr Field ccr{"CCR", 0, 32};
        static constexpr Field fields[]{ccr};
        static constexpr Register reg{"CCR", 0x34, 0x0000, fields, {4, 4, 1}};
    };

    /// Break and dead-time register (17.4.18). LOCK is written once: the
    /// first write to the register freezes it until the next reset.
    struct Bdtr {
        static constexpr Field dtg{"DTG", 0, 8, level1};
        static constexpr Field lock{"LOCK", 8, 2};
        static constexpr Field ossi{"OSSI", 10, 1, level2};
        static constexpr Field ossr{"OSSR", 11, 1, level2};
        static constexpr Field bke{"BKE", 12, 1, level1};
        static constexpr Field bkp{"BKP", 13, 1, level1};
        static constexpr Field aoe{"AOE", 14, 1, level1};
        static constexpr Field moe{"MOE", 15};
        static constexpr Field fields[]{dtg, lock, ossi, ossr, bke, bkp, aoe, moe};
        static constexpr Register reg{"BDTR", 0x44, 0x0000, fields};
    };

    /// DMA control register (17.4.19) and the address a burst goes through
    /// (17.4.20): an access to DMAR is one to the register DBA words from
    /// CR1, then to the next, DBL + 1 of them for one request.
    struct Dcr {
        static constexpr Field dba{"DBA", 0, 5};
        static constexpr Field dbl{"DBL", 8, 5};
        static constexpr Field fields[]{dba, dbl};
        static constexpr Register reg{"DCR", 0x48, 0x0000, fields};
    };
    struct Dmar {
        static constexpr Field dmab{"DMAB", 0, 32, Access::port};
        static constexpr Field fields[]{dmab};
        static constexpr Register reg{"DMAR", 0x4C, 0x0000, fields};
    };

    /// Option register: one field on each of three instances, TIM2's
    /// (18.4.19), TIM5's (18.4.20) and TIM11's (19.5.11).
    struct Or {
        static constexpr Field ti1_rmp{"TI1_RMP", 0, 2};
        static constexpr Field ti4_rmp{"TI4_RMP", 6, 2};
        static constexpr Field itr1_rmp{"ITR1_RMP", 10, 2};
        static constexpr Field fields[]{ti1_rmp, ti4_rmp, itr1_rmp};
        static constexpr Register reg{"OR", 0x50, 0x0000, fields};
    };

    static constexpr Register registers[]{Cr1::reg,  Cr2::reg,        Smcr::reg,  Dier::reg,       Sr::reg,
                                          Egr::reg,  Ccmr1::reg,      Ccmr1Input::reg, Ccmr2::reg, Ccmr2Input::reg,
                                          Ccer::reg, Cnt::reg,        Psc::reg,   Arr::reg,        Rcr::reg,
                                          Ccr::reg,  Bdtr::reg,       Dcr::reg,   Dmar::reg,       Or::reg};
    static constexpr RegisterBlock block{"timer_v1", 0x54, registers};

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
        Word OR;
    };
};

static_assert(well_formed(TimerV1Regs::block));
static_assert(TimerV1Regs::slaved.mask == TimerV1Regs::Smcr::sms &&
              TimerV1Regs::level1.mask == TimerV1Regs::Bdtr::lock);
static_assert(offsetof(TimerV1Regs::Block<MmioWord>, CCMR1) == TimerV1Regs::Ccmr1::reg.offset &&
              offsetof(TimerV1Regs::Block<MmioWord>, CNT) == TimerV1Regs::Cnt::reg.offset &&
              offsetof(TimerV1Regs::Block<MmioWord>, CCR) == TimerV1Regs::Ccr::reg.offset &&
              offsetof(TimerV1Regs::Block<MmioWord>, BDTR) == TimerV1Regs::Bdtr::reg.offset &&
              offsetof(TimerV1Regs::Block<MmioWord>, OR) == TimerV1Regs::Or::reg.offset &&
              sizeof(TimerV1Regs::Block<MmioWord>) == TimerV1Regs::block.size,
              "the map and the description put a register at one offset");

} // namespace brio
