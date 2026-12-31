/*
 * adc_v3.hpp
 *
 * The registers of one converter of ST's ADC, version 3: the one with a
 * deep power-down and a regulator of its own, a regular and an injected
 * sequence, three watchdogs, an oversampler, four offsets and
 * differential inputs. The STM32G4 and the STM32H5 carry it. What two
 * converters of one block share (the clock, the internal inputs, the dual
 * mode) is a second block, regs/adc_common_v3.hpp. This file is the
 * description the driver (brio/st/adc_v3.hpp), the host's model
 * (brio/host/sim_adc_v3.hpp) and the bench suite are written against, in
 * the words of util/register.hpp.
 *
 * The source is the manual, read in two copies: RM0481 Rev 5 section 28.6
 * (STM32H5) and RM0440 Rev 9 section 21.7 (STM32G4). Section numbers below
 * are RM0481's. The two agree but for what one family has and the other
 * lacks, and the description carries the union: the twentieth channel
 * (SMP19, bit 19 of AWD2CR, AWD3CR and DIFSEL) and the option register are
 * the STM32H5's, the gain compensation (GCOMP) is the STM32G4's. The
 * device headers and the SVD files of both families were compared with it
 * field by field (test/st_registers says how, and lists where one of them
 * disagrees and which source is right).
 *
 * The locks are the manual's notes. "Software is allowed to write these
 * bits only when ADSTART = 0" is `regular`, the same with JADSTART is
 * `injected`, with both `idle`; "only when the ADCs are disabled (ADCAL =
 * 0, JADSTART = 0, ADSTART = 0, ADSTP = 0, ADDIS = 0 and ADEN = 0)" is
 * `disabled`. Three rules do not fit a lock and are the model's: the bits
 * of CR that set only when others stand, CALFACT, which is written only
 * while the converter is ENABLED and idle, and the thresholds of the
 * watchdogs, whose register notes ask for an idle converter while 28.4.28
 * says that they "can be modified while an A/D conversion is ongoing": they
 * carry no lock here.
 */

#pragma once

#include <stddef.h>

#include "util/register.hpp"

namespace brio {

struct AdcV3Regs {
    static constexpr Lock regular{"ADSTART", 0x08, 1u << 2};
    static constexpr Lock injected{"JADSTART", 0x08, 1u << 3};
    static constexpr Lock idle{"ADSTART, JADSTART", 0x08, (1u << 2) | (1u << 3)};
    static constexpr Lock disabled{"ADEN and every command", 0x08, 0x8000'003Fu};

    /// Interrupt and status register (28.6.1). EOC falls to a read of DR
    /// too, JEOC to a read of a JDR.
    struct Isr {
        static constexpr Field adrdy{"ADRDY", 0, 1, Access::rc_w1};
        static constexpr Field eosmp{"EOSMP", 1, 1, Access::rc_w1};
        static constexpr Field eoc{"EOC", 2, 1, Access::rc_w1};
        static constexpr Field eos{"EOS", 3, 1, Access::rc_w1};
        static constexpr Field ovr{"OVR", 4, 1, Access::rc_w1};
        static constexpr Field jeoc{"JEOC", 5, 1, Access::rc_w1};
        static constexpr Field jeos{"JEOS", 6, 1, Access::rc_w1};
        static constexpr Field awd1{"AWD1", 7, 1, Access::rc_w1};
        static constexpr Field awd2{"AWD2", 8, 1, Access::rc_w1};
        static constexpr Field awd3{"AWD3", 9, 1, Access::rc_w1};
        static constexpr Field jqovf{"JQOVF", 10, 1, Access::rc_w1};
        static constexpr Field fields[]{adrdy, eosmp, eoc, eos, ovr, jeoc, jeos, awd1, awd2, awd3, jqovf};
        static constexpr Register reg{"ISR", 0x00, 0x0000'0000, fields};
    };

    /// Interrupt enable register (28.6.2).
    struct Ier {
        static constexpr Field adrdyie{"ADRDYIE", 0, 1, idle};
        static constexpr Field eosmpie{"EOSMPIE", 1, 1, regular};
        static constexpr Field eocie{"EOCIE", 2, 1, regular};
        static constexpr Field eosie{"EOSIE", 3, 1, regular};
        static constexpr Field ovrie{"OVRIE", 4, 1, regular};
        static constexpr Field jeocie{"JEOCIE", 5, 1, injected};
        static constexpr Field jeosie{"JEOSIE", 6, 1, injected};
        static constexpr Field awd1ie{"AWD1IE", 7, 1, idle};
        static constexpr Field awd2ie{"AWD2IE", 8, 1, idle};
        static constexpr Field awd3ie{"AWD3IE", 9, 1, idle};
        static constexpr Field jqovfie{"JQOVFIE", 10, 1, injected};
        static constexpr Field fields[]{adrdyie, eosmpie, eocie,  eosie,  ovrie,  jeocie,
                                        jeosie,  awd1ie,  awd2ie, awd3ie, jqovfie};
        static constexpr Register reg{"IER", 0x04, 0x0000'0000, fields};
    };

    /// Control register (28.6.3): the commands, each set by software and
    /// cleared by the hardware when it is done, and the power bits.
    struct Cr {
        static constexpr Field aden{"ADEN", 0, 1, Access::rs};
        static constexpr Field addis{"ADDIS", 1, 1, Access::rs};
        static constexpr Field adstart{"ADSTART", 2, 1, Access::rs};
        static constexpr Field jadstart{"JADSTART", 3, 1, Access::rs};
        static constexpr Field adstp{"ADSTP", 4, 1, Access::rs};
        static constexpr Field jadstp{"JADSTP", 5, 1, Access::rs};
        static constexpr Field advregen{"ADVREGEN", 28, 1, disabled};
        static constexpr Field deeppwd{"DEEPPWD", 29, 1, disabled};
        static constexpr Field adcaldif{"ADCALDIF", 30, 1, disabled};  ///< which factor ADCAL finds
        static constexpr Field adcal{"ADCAL", 31, 1, Access::rs};
        static constexpr Field fields[]{aden,   addis,    adstart, jadstart, adstp,
                                        jadstp, advregen, deeppwd, adcaldif, adcal};
        static constexpr Register reg{"CR", 0x08, 0x2000'0000, fields};
        /// Every bit software sets and the hardware clears: a write that
        /// changes one of the others carries these as zero.
        static constexpr uint32_t commands = 0x8000'003Fu;
    };

    /// Configuration register (28.6.4).
    struct Cfgr {
        static constexpr Field dmaen{"DMAEN", 0, 1, idle};
        static constexpr Field dmacfg{"DMACFG", 1, 1, idle};         ///< 0 = one shot, 1 = circular
        static constexpr Field res{"RES", 3, 2, idle};               ///< 12, 10, 8, 6 bits
        static constexpr Field extsel{"EXTSEL", 5, 5, regular};
        static constexpr Field exten{"EXTEN", 10, 2, regular};
        static constexpr Field ovrmod{"OVRMOD", 12, 1, regular};     ///< 0 = keep the old data, 1 = the new
        static constexpr Field cont{"CONT", 13, 1, regular};
        static constexpr Field autdly{"AUTDLY", 14, 1, idle};
        static constexpr Field align{"ALIGN", 15, 1, idle};          ///< 1 = left
        static constexpr Field discen{"DISCEN", 16, 1, regular};
        static constexpr Field discnum{"DISCNUM", 17, 3, regular};   ///< conversions per trigger, less one
        static constexpr Field jdiscen{"JDISCEN", 20, 1, injected};
        static constexpr Field jqm{"JQM", 21, 1, injected};
        static constexpr Field awd1sgl{"AWD1SGL", 22, 1, idle};
        static constexpr Field awd1en{"AWD1EN", 23, 1, regular};
        static constexpr Field jawd1en{"JAWD1EN", 24, 1, injected};
        static constexpr Field jauto{"JAUTO", 25, 1, idle};
        static constexpr Field awd1ch{"AWD1CH", 26, 5, idle};
        static constexpr Field jqdis{"JQDIS", 31, 1, idle};          ///< a change of it clears JSQR
        static constexpr Field fields[]{dmaen,   dmacfg, res,     extsel, exten,  ovrmod,  cont,  autdly, align, discen,
                                        discnum, jdiscen, jqm,    awd1sgl, awd1en, jawd1en, jauto, awd1ch, jqdis};
        static constexpr Register reg{"CFGR", 0x0C, 0x8000'0000, fields};
    };

    /// Configuration register 2 (28.6.5): the oversampler and the two other
    /// ways to time a sampling. GCOMP is the STM32G4's.
    struct Cfgr2 {
        static constexpr Field rovse{"ROVSE", 0, 1, idle};
        static constexpr Field jovse{"JOVSE", 1, 1, idle};
        static constexpr Field ovsr{"OVSR", 2, 3, regular};          ///< 2^(OVSR + 1) conversions summed
        static constexpr Field ovss{"OVSS", 5, 4, regular};          ///< the sum shifted right by so many bits
        static constexpr Field trovs{"TROVS", 9, 1, regular};
        static constexpr Field rovsm{"ROVSM", 10, 1, regular};
        static constexpr Field gcomp{"GCOMP", 16, 1, regular};
        static constexpr Field swtrig{"SWTRIG", 25, 1, regular};
        static constexpr Field bulb{"BULB", 26, 1, regular};
        static constexpr Field smptrig{"SMPTRIG", 27, 1, regular};
        static constexpr Field fields[]{rovse, jovse, ovsr, ovss, trovs, rovsm, gcomp, swtrig, bulb, smptrig};
        static constexpr Register reg{"CFGR2", 0x10, 0x0000'0000, fields};
    };

    /// Sample time registers (28.6.6, 28.6.7): three bits a channel. SMP19
    /// is the STM32H5's.
    struct Smpr1 {
        static constexpr Field smp0{"SMP0", 0, 3, idle};
        static constexpr Field smp1{"SMP1", 3, 3, idle};
        static constexpr Field smp2{"SMP2", 6, 3, idle};
        static constexpr Field smp3{"SMP3", 9, 3, idle};
        static constexpr Field smp4{"SMP4", 12, 3, idle};
        static constexpr Field smp5{"SMP5", 15, 3, idle};
        static constexpr Field smp6{"SMP6", 18, 3, idle};
        static constexpr Field smp7{"SMP7", 21, 3, idle};
        static constexpr Field smp8{"SMP8", 24, 3, idle};
        static constexpr Field smp9{"SMP9", 27, 3, idle};
        static constexpr Field smpplus{"SMPPLUS", 31, 1, idle};      ///< the shortest time is 3.5 cycles, not 2.5
        static constexpr Field fields[]{smp0, smp1, smp2, smp3, smp4, smp5, smp6, smp7, smp8, smp9, smpplus};
        static constexpr Register reg{"SMPR1", 0x14, 0x0000'0000, fields};
    };
    struct Smpr2 {
        static constexpr Field smp10{"SMP10", 0, 3, idle};
        static constexpr Field smp11{"SMP11", 3, 3, idle};
        static constexpr Field smp12{"SMP12", 6, 3, idle};
        static constexpr Field smp13{"SMP13", 9, 3, idle};
        static constexpr Field smp14{"SMP14", 12, 3, idle};
        static constexpr Field smp15{"SMP15", 15, 3, idle};
        static constexpr Field smp16{"SMP16", 18, 3, idle};
        static constexpr Field smp17{"SMP17", 21, 3, idle};
        static constexpr Field smp18{"SMP18", 24, 3, idle};
        static constexpr Field smp19{"SMP19", 27, 3, idle};
        static constexpr Field fields[]{smp10, smp11, smp12, smp13, smp14, smp15, smp16, smp17, smp18, smp19};
        static constexpr Register reg{"SMPR2", 0x18, 0x0000'0000, fields};
    };

    /// Watchdog threshold registers (28.6.8 to 28.6.10): the first compares
    /// twelve bits, the other two the upper eight.
    struct Tr1 {
        static constexpr Field lt1{"LT1", 0, 12};
        static constexpr Field awdfilt{"AWDFILT", 12, 3, regular};   ///< detections in a row, less one
        static constexpr Field ht1{"HT1", 16, 12};
        static constexpr Field fields[]{lt1, awdfilt, ht1};
        static constexpr Register reg{"TR1", 0x20, 0x0FFF'0000, fields};
    };
    struct Tr2 {
        static constexpr Field lt2{"LT2", 0, 8};
        static constexpr Field ht2{"HT2", 16, 8};
        static constexpr Field fields[]{lt2, ht2};
        static constexpr Register reg{"TR2", 0x24, 0x00FF'0000, fields};
    };
    struct Tr3 {
        static constexpr Field lt3{"LT3", 0, 8};
        static constexpr Field ht3{"HT3", 16, 8};
        static constexpr Field fields[]{lt3, ht3};
        static constexpr Register reg{"TR3", 0x28, 0x00FF'0000, fields};
    };

    /// Regular sequence registers (28.6.11 to 28.6.14): the length, less
    /// one, and sixteen ranks of five bits.
    struct Sqr1 {
        static constexpr Field l{"L", 0, 4, regular};
        static constexpr Field sq1{"SQ1", 6, 5, regular};
        static constexpr Field sq2{"SQ2", 12, 5, regular};
        static constexpr Field sq3{"SQ3", 18, 5, regular};
        static constexpr Field sq4{"SQ4", 24, 5, regular};
        static constexpr Field fields[]{l, sq1, sq2, sq3, sq4};
        static constexpr Register reg{"SQR1", 0x30, 0x0000'0000, fields};
    };
    struct Sqr2 {
        static constexpr Field sq5{"SQ5", 0, 5, regular};
        static constexpr Field sq6{"SQ6", 6, 5, regular};
        static constexpr Field sq7{"SQ7", 12, 5, regular};
        static constexpr Field sq8{"SQ8", 18, 5, regular};
        static constexpr Field sq9{"SQ9", 24, 5, regular};
        static constexpr Field fields[]{sq5, sq6, sq7, sq8, sq9};
        static constexpr Register reg{"SQR2", 0x34, 0x0000'0000, fields};
    };
    struct Sqr3 {
        static constexpr Field sq10{"SQ10", 0, 5, regular};
        static constexpr Field sq11{"SQ11", 6, 5, regular};
        static constexpr Field sq12{"SQ12", 12, 5, regular};
        static constexpr Field sq13{"SQ13", 18, 5, regular};
        static constexpr Field sq14{"SQ14", 24, 5, regular};
        static constexpr Field fields[]{sq10, sq11, sq12, sq13, sq14};
        static constexpr Register reg{"SQR3", 0x38, 0x0000'0000, fields};
    };
    struct Sqr4 {
        static constexpr Field sq15{"SQ15", 0, 5, regular};
        static constexpr Field sq16{"SQ16", 6, 5, regular};
        static constexpr Field fields[]{sq15, sq16};
        static constexpr Register reg{"SQR4", 0x3C, 0x0000'0000, fields};
    };

    /// Regular data register (28.6.15). With OVRMOD = 0 it is the head of a
    /// queue of three (28.4.28).
    struct Dr {
        static constexpr Field rdata{"RDATA", 0, 16, Access::r};
        static constexpr Field fields[]{rdata};
        static constexpr Register reg{"DR", 0x40, 0x0000'0000, fields};
    };

    /// Injected sequence register (28.6.16): the length less one, the
    /// trigger and the four ranks, in one word.
    struct Jsqr {
        static constexpr Field jl{"JL", 0, 2, injected};
        static constexpr Field jextsel{"JEXTSEL", 2, 5, injected};
        static constexpr Field jexten{"JEXTEN", 7, 2, injected};
        static constexpr Field jsq1{"JSQ1", 9, 5, injected};
        static constexpr Field jsq2{"JSQ2", 15, 5, injected};
        static constexpr Field jsq3{"JSQ3", 21, 5, injected};
        static constexpr Field jsq4{"JSQ4", 27, 5, injected};
        static constexpr Field fields[]{jl, jextsel, jexten, jsq1, jsq2, jsq3, jsq4};
        static constexpr Register reg{"JSQR", 0x4C, 0x0000'0000, fields};
    };

    /// Offset registers (28.6.17), four of them.
    struct Ofr {
        static constexpr Field offset{"OFFSET", 0, 12, idle};
        static constexpr Field offsetpos{"OFFSETPOS", 24, 1, idle};  ///< 1 = added, 0 = subtracted
        static constexpr Field saten{"SATEN", 25, 1, idle};          ///< the result clamped to 0..0xFFF
        static constexpr Field offset_ch{"OFFSET_CH", 26, 5, idle};
        static constexpr Field offset_en{"OFFSET_EN", 31, 1, idle};
        static constexpr Field fields[]{offset, offsetpos, saten, offset_ch, offset_en};
        static constexpr Register reg{"OFR", 0x60, 0x0000'0000, fields, Repeat{4, 4, 1}};
    };

    /// Injected data registers (28.6.18), one a rank.
    struct Jdr {
        static constexpr Field jdata{"JDATA", 0, 16, Access::r};
        static constexpr Field fields[]{jdata};
        static constexpr Register reg{"JDR", 0x80, 0x0000'0000, fields, Repeat{4, 4, 1}};
    };

    /// The channels the second and the third watchdog guard, a bit each
    /// (28.6.19, 28.6.20). Bit 19 is the STM32H5's.
    struct Awd2cr {
        static constexpr Field awd2ch{"AWD2CH", 0, 20, idle};
        static constexpr Field fields[]{awd2ch};
        static constexpr Register reg{"AWD2CR", 0xA0, 0x0000'0000, fields};
    };
    struct Awd3cr {
        static constexpr Field awd3ch{"AWD3CH", 0, 20, idle};
        static constexpr Field fields[]{awd3ch};
        static constexpr Register reg{"AWD3CR", 0xA4, 0x0000'0000, fields};
    };

    /// Differential mode selection register (28.6.21), a bit a channel.
    /// Channel 0's reads 0: it is single-ended by its wiring. Bit 19 is the
    /// STM32H5's.
    struct Difsel {
        static constexpr Field difsel{"DIFSEL", 0, 20, disabled};
        static constexpr Field fields[]{difsel};
        static constexpr Register reg{"DIFSEL", 0xB0, 0x0000'0000, fields};
    };

    /// Calibration factors (28.6.22), written only while the converter is
    /// enabled and idle.
    struct Calfact {
        static constexpr Field calfact_s{"CALFACT_S", 0, 7};
        static constexpr Field calfact_d{"CALFACT_D", 16, 7};
        static constexpr Field fields[]{calfact_s, calfact_d};
        static constexpr Register reg{"CALFACT", 0xB4, 0x0000'0000, fields};
    };

    /// Gain compensation (RM0440 21.7.23): the STM32G4's.
    struct Gcomp {
        static constexpr Field gcompcoeff{"GCOMPCOEFF", 0, 14, idle};
        static constexpr Field fields[]{gcompcoeff};
        static constexpr Register reg{"GCOMP", 0xC0, 0x0000'0000, fields};
    };

    /// Option register (28.6.23): the STM32H5's. What its bit switches is
    /// the chip's to say, and differs with the converter.
    struct Or {
        static constexpr Field op0{"OP0", 0};
        static constexpr Field fields[]{op0};
        static constexpr Register reg{"OR", 0xC8, 0x0000'0000, fields};
    };

    static constexpr Register registers[]{
        Isr::reg,  Ier::reg,  Cr::reg,   Cfgr::reg, Cfgr2::reg, Smpr1::reg, Smpr2::reg,  Tr1::reg,    Tr2::reg,
        Tr3::reg,  Sqr1::reg, Sqr2::reg, Sqr3::reg, Sqr4::reg,  Dr::reg,    Jsqr::reg,   Ofr::reg,    Jdr::reg,
        Awd2cr::reg, Awd3cr::reg, Difsel::reg, Calfact::reg, Gcomp::reg, Or::reg};
    static constexpr RegisterBlock block{"adc_v3", 0xCC, registers};
    static_assert(well_formed(block));

    /// The block as memory lays it out, over any register word.
    template <typename Word>
    struct Block {
        Word ISR, IER, CR, CFGR, CFGR2;     // 0x00
        Word SMPR1, SMPR2, reserved1C;      // 0x14
        Word TR1, TR2, TR3, reserved2C;     // 0x20
        Word SQR1, SQR2, SQR3, SQR4;        // 0x30
        Word DR, reserved44[2];             // 0x40
        Word JSQR, reserved50[4];           // 0x4C
        Word OFR[4], reserved70[4];         // 0x60
        Word JDR[4], reserved90[4];         // 0x80
        Word AWD2CR, AWD3CR, reservedA8[2]; // 0xA0
        Word DIFSEL, CALFACT, reservedB8[2]; // 0xB0
        Word GCOMP, reservedC4;             // 0xC0
        Word OR;                            // 0xC8
    };
};

static_assert(sizeof(AdcV3Regs::Block<MmioWord>) == AdcV3Regs::block.size);
static_assert(offsetof(AdcV3Regs::Block<MmioWord>, CFGR2) == AdcV3Regs::Cfgr2::reg.offset);
static_assert(offsetof(AdcV3Regs::Block<MmioWord>, TR1) == AdcV3Regs::Tr1::reg.offset);
static_assert(offsetof(AdcV3Regs::Block<MmioWord>, SQR1) == AdcV3Regs::Sqr1::reg.offset);
static_assert(offsetof(AdcV3Regs::Block<MmioWord>, DR) == AdcV3Regs::Dr::reg.offset);
static_assert(offsetof(AdcV3Regs::Block<MmioWord>, JSQR) == AdcV3Regs::Jsqr::reg.offset);
static_assert(offsetof(AdcV3Regs::Block<MmioWord>, OFR) == AdcV3Regs::Ofr::reg.offset);
static_assert(offsetof(AdcV3Regs::Block<MmioWord>, JDR) == AdcV3Regs::Jdr::reg.offset);
static_assert(offsetof(AdcV3Regs::Block<MmioWord>, AWD2CR) == AdcV3Regs::Awd2cr::reg.offset);
static_assert(offsetof(AdcV3Regs::Block<MmioWord>, DIFSEL) == AdcV3Regs::Difsel::reg.offset);
static_assert(offsetof(AdcV3Regs::Block<MmioWord>, GCOMP) == AdcV3Regs::Gcomp::reg.offset);
static_assert(offsetof(AdcV3Regs::Block<MmioWord>, OR) == AdcV3Regs::Or::reg.offset);

} // namespace brio
