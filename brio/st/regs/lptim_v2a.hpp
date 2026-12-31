/*
 * lptim_v2a.hpp
 *
 * The registers of ST's low-power timer, version 2a: one 16-bit counter
 * with an autoreload value, a repetition counter and up to two channels,
 * each a compare output or an input capture. The STM32H5 carries it. This
 * file is the description the driver (brio/st/lptim_v2a.hpp), the host's
 * model (brio/host/sim_lptim_v2a.hpp) and the bench suite are written
 * against, in the words of util/register.hpp.
 *
 * The source is RM0481 Rev 5 section 48.7. The device headers and the SVD
 * file of the family were compared with it field by field
 * (test/st_registers says how, and lists where one of them disagrees). The
 * manual draws ISR, ICR and DIER once for the output mode, once for the
 * input mode and once for the instance without channels; the three
 * drawings put no two meanings on one bit but on CCxIF, so each register is
 * described once, with every bit.
 *
 * The manual splits the registers by the ENABLE bit. CFGR and CFGR2 "must
 * only be modified when the LPTIM is disabled" (48.7.10, 48.7.15): that is
 * the lock `disabled` below. DIER, CCR1, ARR, RCR and CCR2 are written only
 * while it is enabled (48.7.9, 48.7.12, 48.7.13, 48.7.16, 48.7.18), and so
 * are the four other bits of CR (48.7.11): a Lock has no word for that
 * opposite rule, so `needs_enable` names the registers it holds for, and the
 * host's model judges it. A channel's own fields are frozen under its CCxE
 * (48.7.17).
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include "util/register.hpp"

namespace brio {

struct LptimV2aRegs {
    static constexpr Lock disabled{"ENABLE", 0x10, 1u << 0};
    static constexpr Lock channel1_off{"CC1E", 0x2C, 1u << 1};
    static constexpr Lock channel2_off{"CC2E", 0x2C, 1u << 17};

    /// Interrupt and status register (48.7.1 to 48.7.3).
    struct Isr {
        static constexpr Field cc1if{"CC1IF", 0, 1, Access::r};///< channel 1: CNT reached CCR1, or a capture was made
        static constexpr Field arrm{"ARRM", 1, 1, Access::r}; ///< CNT reached ARR
        static constexpr Field exttrig{"EXTTRIG", 2, 1, Access::r};///< a valid external trigger edge
        static constexpr Field cmp1ok{"CMP1OK", 3, 1, Access::r};///< the last write to CCR1 has landed
        static constexpr Field arrok{"ARROK", 4, 1, Access::r};///< the last write to ARR has landed
        static constexpr Field up{"UP", 5, 1, Access::r};     ///< encoder: the direction became up
        static constexpr Field down{"DOWN", 6, 1, Access::r}; ///< encoder: the direction became down
        static constexpr Field ue{"UE", 7, 1, Access::r};     ///< an update event: the repetition counter underflowed
        static constexpr Field repok{"REPOK", 8, 1, Access::r};///< the last write to RCR has landed
        static constexpr Field cc2if{"CC2IF", 9, 1, Access::r};///< channel 2's CC1IF
        static constexpr Field cc1of{"CC1OF", 12, 1, Access::r};///< a capture was made with CC1IF still set
        static constexpr Field cc2of{"CC2OF", 13, 1, Access::r};///< channel 2's CC1OF
        static constexpr Field cmp2ok{"CMP2OK", 19, 1, Access::r};///< the last write to CCR2 has landed
        static constexpr Field dierok{"DIEROK", 24, 1, Access::r};///< the last write to DIER has landed
        static constexpr Field fields[]{cc1if, arrm, exttrig, cmp1ok, arrok, up, down, ue, repok, cc2if, cc1of,
                                        cc2of, cmp2ok, dierok};
        static constexpr Register reg{"ISR", 0x00, 0x0000, fields};
    };

    /// Interrupt clear register (48.7.4 to 48.7.6): writing 1 clears the flag
    /// of the same position in ISR.
    struct Icr {
        static constexpr Field cc1cf{"CC1CF", 0, 1, Access::w};
        static constexpr Field arrmcf{"ARRMCF", 1, 1, Access::w};
        static constexpr Field exttrigcf{"EXTTRIGCF", 2, 1, Access::w};
        static constexpr Field cmp1okcf{"CMP1OKCF", 3, 1, Access::w};
        static constexpr Field arrokcf{"ARROKCF", 4, 1, Access::w};
        static constexpr Field upcf{"UPCF", 5, 1, Access::w};
        static constexpr Field downcf{"DOWNCF", 6, 1, Access::w};
        static constexpr Field uecf{"UECF", 7, 1, Access::w};
        static constexpr Field repokcf{"REPOKCF", 8, 1, Access::w};
        static constexpr Field cc2cf{"CC2CF", 9, 1, Access::w};
        static constexpr Field cc1ocf{"CC1OCF", 12, 1, Access::w};
        static constexpr Field cc2ocf{"CC2OCF", 13, 1, Access::w};
        static constexpr Field cmp2okcf{"CMP2OKCF", 19, 1, Access::w};
        static constexpr Field dierokcf{"DIEROKCF", 24, 1, Access::w};
        static constexpr Field fields[]{cc1cf, arrmcf, exttrigcf, cmp1okcf, arrokcf, upcf, downcf, uecf,
                                        repokcf, cc2cf, cc1ocf, cc2ocf, cmp2okcf, dierokcf};
        static constexpr Register reg{"ICR", 0x04, 0x0000, fields};
    };

    /// Interrupt enable register (48.7.7 to 48.7.9), at the flags' own
    /// positions, with the three DMA enables. A write takes effect in the
    /// kernel clock's domain and DIEROK says when.
    struct Dier {
        static constexpr Field cc1ie{"CC1IE", 0};
        static constexpr Field arrmie{"ARRMIE", 1};
        static constexpr Field exttrigie{"EXTTRIGIE", 2};
        static constexpr Field cmp1okie{"CMP1OKIE", 3};
        static constexpr Field arrokie{"ARROKIE", 4};
        static constexpr Field upie{"UPIE", 5};
        static constexpr Field downie{"DOWNIE", 6};
        static constexpr Field ueie{"UEIE", 7};
        static constexpr Field repokie{"REPOKIE", 8};
        static constexpr Field cc2ie{"CC2IE", 9};
        static constexpr Field cc1oie{"CC1OIE", 12};
        static constexpr Field cc2oie{"CC2OIE", 13};
        static constexpr Field cc1de{"CC1DE", 16};        ///< a DMA request at each capture of channel 1
        static constexpr Field cmp2okie{"CMP2OKIE", 19};
        static constexpr Field uede{"UEDE", 23};          ///< a DMA request at each update event
        static constexpr Field cc2de{"CC2DE", 25};        ///< a DMA request at each capture of channel 2
        static constexpr Field fields[]{cc1ie, arrmie, exttrigie, cmp1okie, arrokie, upie, downie, ueie,
                                        repokie, cc2ie, cc1oie, cc2oie, cc1de, cmp2okie, uede, cc2de};
        static constexpr Register reg{"DIER", 0x08, 0x0000, fields};
    };

    /// Configuration register (48.7.10).
    struct Cfgr {
        static constexpr Field cksel{"CKSEL", 0, 1, disabled};           ///< 0 = the kernel clock, 1 = Input1
        static constexpr Field ckpol{"CKPOL", 1, 2, disabled};           ///< the edge, or the encoder's sub-mode
        static constexpr Field ckflt{"CKFLT", 3, 2, disabled};
        static constexpr Field trgflt{"TRGFLT", 6, 2, disabled};
        static constexpr Field presc{"PRESC", 9, 3, disabled};           ///< the clock / 2^PRESC
        static constexpr Field trigsel{"TRIGSEL", 13, 3, disabled};
        static constexpr Field trigen{"TRIGEN", 17, 2, disabled};
        static constexpr Field timout{"TIMOUT", 19, 1, disabled};
        static constexpr Field wave{"WAVE", 20, 1, disabled};
        static constexpr Field wavpol{"WAVPOL", 21, 1, disabled};        ///< of the instance without channels alone
        static constexpr Field preload{"PRELOAD", 22, 1, disabled};
        static constexpr Field countmode{"COUNTMODE", 23, 1, disabled};
        static constexpr Field enc{"ENC", 24, 1, disabled};
        static constexpr Field fields[]{cksel,  ckpol, ckflt, trgflt, presc,   trigsel,   trigen,
                                        timout, wave,  wavpol, preload, countmode, enc};
        static constexpr Register reg{"CFGR", 0x0C, 0x0000, fields};
    };

    /// Control register (48.7.11). The two start bits and COUNTRST are set
    /// by software and cleared by the hardware.
    struct Cr {
        static constexpr Field enable{"ENABLE", 0};
        static constexpr Field sngstrt{"SNGSTRT", 1, 1, Access::rs};
        static constexpr Field cntstrt{"CNTSTRT", 2, 1, Access::rs};
        static constexpr Field countrst{"COUNTRST", 3, 1, Access::rs};
        static constexpr Field rstare{"RSTARE", 4};
        static constexpr Field fields[]{enable, sngstrt, cntstrt, countrst, rstare};
        static constexpr Register reg{"CR", 0x10, 0x0000, fields};
    };

    /// Capture/compare register 1 (48.7.12): the compare value, or the last
    /// capture.
    struct Ccr1 {
        static constexpr Field ccr1{"CCR1", 0, 16};
        static constexpr Field fields[]{ccr1};
        static constexpr Register reg{"CCR1", 0x14, 0x0000, fields};
    };

    /// Autoreload register (48.7.13): "strictly greater than" the compare
    /// values.
    struct Arr {
        static constexpr Field arr{"ARR", 0, 16};
        static constexpr Field fields[]{arr};
        static constexpr Register reg{"ARR", 0x18, 0x0001, fields};
    };

    /// Counter register (48.7.14): on a kernel clock asynchronous to the bus
    /// a value is reliable once two consecutive reads agree.
    struct Cnt {
        static constexpr Field cnt{"CNT", 0, 16, Access::r};
        static constexpr Field fields[]{cnt};
        static constexpr Register reg{"CNT", 0x1C, 0x0000, fields};
    };

    /// Configuration register 2 (48.7.15): what each input and each capture
    /// is connected to.
    struct Cfgr2 {
        static constexpr Field in1sel{"IN1SEL", 0, 2, disabled};
        static constexpr Field in2sel{"IN2SEL", 4, 2, disabled};
        static constexpr Field ic1sel{"IC1SEL", 16, 2, disabled};
        static constexpr Field ic2sel{"IC2SEL", 20, 2, disabled};
        static constexpr Field fields[]{in1sel, in2sel, ic1sel, ic2sel};
        static constexpr Register reg{"CFGR2", 0x24, 0x0000, fields};
    };

    /// Repetition register (48.7.16): an update event every REP + 1 periods.
    struct Rcr {
        static constexpr Field rep{"REP", 0, 8};
        static constexpr Field fields[]{rep};
        static constexpr Register reg{"RCR", 0x28, 0x0000, fields};
    };

    /// Capture/compare mode register 1 (48.7.17), both channels.
    struct Ccmr1 {
        static constexpr Field cc1sel{"CC1SEL", 0, 1, channel1_off};         ///< 0 = output (PWM), 1 = input (capture)
        static constexpr Field cc1e{"CC1E", 1};
        static constexpr Field cc1p{"CC1P", 2, 2, channel1_off};           ///< the output's polarity, or the capture's edge
        static constexpr Field ic1psc{"IC1PSC", 8, 2, channel1_off};       ///< a capture every 2^ICPSC edges
        static constexpr Field ic1f{"IC1F", 12, 2, channel1_off};
        static constexpr Field cc2sel{"CC2SEL", 16, 1, channel2_off};         ///< 0 = output (PWM), 1 = input (capture)
        static constexpr Field cc2e{"CC2E", 17};
        static constexpr Field cc2p{"CC2P", 18, 2, channel2_off};           ///< the output's polarity, or the capture's edge
        static constexpr Field ic2psc{"IC2PSC", 24, 2, channel2_off};       ///< a capture every 2^ICPSC edges
        static constexpr Field ic2f{"IC2F", 28, 2, channel2_off};
        static constexpr Field fields[]{cc1sel, cc1e, cc1p, ic1psc, ic1f, cc2sel, cc2e, cc2p, ic2psc, ic2f};
        static constexpr Register reg{"CCMR1", 0x2C, 0x0000, fields};
    };

    /// Capture/compare register 2 (48.7.18).
    struct Ccr2 {
        static constexpr Field ccr2{"CCR2", 0, 16};
        static constexpr Field fields[]{ccr2};
        static constexpr Register reg{"CCR2", 0x34, 0x0000, fields};
    };

    /// The registers written only while ENABLE stands.
    static constexpr uint16_t needs_enable[]{Dier::reg.offset, Ccr1::reg.offset, Arr::reg.offset, Rcr::reg.offset,
                                             Ccr2::reg.offset};

    static constexpr Register registers[]{Isr::reg, Icr::reg,   Dier::reg, Cfgr::reg,  Cr::reg,  Ccr1::reg, Arr::reg,
                                          Cnt::reg, Cfgr2::reg, Rcr::reg,  Ccmr1::reg, Ccr2::reg};
    static constexpr RegisterBlock block{"lptim_v2a", 0x38, registers};

    /// The block's map: `Word` is a memory-mapped register on a chip and a
    /// model's word on the host.
    template <typename Word>
    struct Block {
        Word ISR;
        Word ICR;
        Word DIER;
        Word CFGR;
        Word CR;
        Word CCR1;
        Word ARR;
        Word CNT;
        Word reserved0;
        Word CFGR2;
        Word RCR;
        Word CCMR1;
        Word reserved1;
        Word CCR2;
    };
};

static_assert(well_formed(LptimV2aRegs::block));
static_assert(LptimV2aRegs::disabled.mask == LptimV2aRegs::Cr::enable &&
              LptimV2aRegs::disabled.offset == LptimV2aRegs::Cr::reg.offset &&
              LptimV2aRegs::channel1_off.mask == LptimV2aRegs::Ccmr1::cc1e &&
              LptimV2aRegs::channel2_off.mask == LptimV2aRegs::Ccmr1::cc2e &&
              LptimV2aRegs::channel2_off.offset == LptimV2aRegs::Ccmr1::reg.offset);
static_assert(offsetof(LptimV2aRegs::Block<MmioWord>, CNT) == LptimV2aRegs::Cnt::reg.offset &&
              offsetof(LptimV2aRegs::Block<MmioWord>, CFGR2) == LptimV2aRegs::Cfgr2::reg.offset &&
              offsetof(LptimV2aRegs::Block<MmioWord>, CCMR1) == LptimV2aRegs::Ccmr1::reg.offset &&
              offsetof(LptimV2aRegs::Block<MmioWord>, CCR2) == LptimV2aRegs::Ccr2::reg.offset &&
              sizeof(LptimV2aRegs::Block<MmioWord>) == LptimV2aRegs::block.size,
              "the map and the description put a register at one offset");

} // namespace brio
