/*
 * adc_v2.hpp
 *
 * The registers of ST's ADC, version 2: one converter with one sequence of
 * channels, chosen by a bit a channel or written as a list of eight, two
 * sampling times that the channels share, three watchdogs, an oversampler
 * and a calibration of its own. The STM32G0 carries it. This file is the
 * description the driver (brio/st/adc_v2.hpp), the host's model
 * (brio/host/sim_adc_v2.hpp) and the bench suite are written against, in
 * the words of util/register.hpp.
 *
 * The source is the manual, RM0444 Rev 6 section 15.12. The device headers
 * and the SVD files of the family were compared with it field by field
 * (test/st_registers says how, and lists where one of them disagrees and
 * which source is right).
 *
 * The common register, CCR, is part of this block: the register map
 * (15.13) gives it with the others, 0x308 above the converter, and the
 * family has one converter for it to serve. ST's headers put it in a
 * structure of its own at that address.
 *
 * CHSELR is one register with two readings, by CFGR1's CHSELRMOD: a bit a
 * channel (15.12.9), and the list of eight (15.12.10), its view "list".
 *
 * The locks are the manual's notes. "Only when ADSTART = 0" is `idle`;
 * "only when ADEN is cleared", which heads CFGR1, CFGR2, AWD2CR and AWD3CR,
 * is `off`; "only when the ADC is disabled (ADCAL = 0, ADSTART = 0, ADSTP =
 * 0, ADDIS = 0 and ADEN = 0)" is `disabled`. Three rules do not fit a lock
 * and are the model's: the bits of CR that set only when others stand;
 * CALFACT, which is written only while the converter is ENABLED and idle;
 * and CHSELR, CHSELRMOD and SCANDIR, whose write is ignored while the one
 * before has not been acknowledged by CCRDY.
 */

#pragma once

#include <stddef.h>

#include "util/register.hpp"

namespace brio {

struct AdcV2Regs {
    static constexpr Lock idle{"ADSTART", 0x08, 1u << 2};
    static constexpr Lock off{"ADEN", 0x08, 1u << 0};
    static constexpr Lock disabled{"ADEN and every command", 0x08, 0x8000'0017u};

    /// Interrupt and status register (15.12.1). EOC falls to a read of DR
    /// too.
    struct Isr {
        static constexpr Field adrdy{"ADRDY", 0, 1, Access::rc_w1};
        static constexpr Field eosmp{"EOSMP", 1, 1, Access::rc_w1};
        static constexpr Field eoc{"EOC", 2, 1, Access::rc_w1};
        static constexpr Field eos{"EOS", 3, 1, Access::rc_w1};
        static constexpr Field ovr{"OVR", 4, 1, Access::rc_w1};
        static constexpr Field awd1{"AWD1", 7, 1, Access::rc_w1};
        static constexpr Field awd2{"AWD2", 8, 1, Access::rc_w1};
        static constexpr Field awd3{"AWD3", 9, 1, Access::rc_w1};
        static constexpr Field eocal{"EOCAL", 11, 1, Access::rc_w1};
        static constexpr Field ccrdy{"CCRDY", 13, 1, Access::rc_w1};  ///< the channels' configuration is in force
        static constexpr Field fields[]{adrdy, eosmp, eoc, eos, ovr, awd1, awd2, awd3, eocal, ccrdy};
        static constexpr Register reg{"ISR", 0x00, 0x0000'0000, fields};
    };

    /// Interrupt enable register (15.12.2).
    struct Ier {
        static constexpr Field adrdyie{"ADRDYIE", 0, 1, idle};
        static constexpr Field eosmpie{"EOSMPIE", 1, 1, idle};
        static constexpr Field eocie{"EOCIE", 2, 1, idle};
        static constexpr Field eosie{"EOSIE", 3, 1, idle};
        static constexpr Field ovrie{"OVRIE", 4, 1, idle};
        static constexpr Field awd1ie{"AWD1IE", 7, 1, idle};
        static constexpr Field awd2ie{"AWD2IE", 8, 1, idle};
        static constexpr Field awd3ie{"AWD3IE", 9, 1, idle};
        static constexpr Field eocalie{"EOCALIE", 11, 1, idle};
        static constexpr Field ccrdyie{"CCRDYIE", 13, 1, idle};
        static constexpr Field fields[]{adrdyie, eosmpie, eocie,  eosie,   ovrie,
                                        awd1ie,  awd2ie,  awd3ie, eocalie, ccrdyie};
        static constexpr Register reg{"IER", 0x04, 0x0000'0000, fields};
    };

    /// Control register (15.12.3): the commands, each set by software and
    /// cleared by the hardware when it is done, and the regulator.
    struct Cr {
        static constexpr Field aden{"ADEN", 0, 1, Access::rs};
        static constexpr Field addis{"ADDIS", 1, 1, Access::rs};
        static constexpr Field adstart{"ADSTART", 2, 1, Access::rs};
        static constexpr Field adstp{"ADSTP", 4, 1, Access::rs};
        static constexpr Field advregen{"ADVREGEN", 28, 1, disabled};
        static constexpr Field adcal{"ADCAL", 31, 1, Access::rs};
        static constexpr Field fields[]{aden, addis, adstart, adstp, advregen, adcal};
        static constexpr Register reg{"CR", 0x08, 0x0000'0000, fields};
        /// Every bit software sets and the hardware clears: a write that
        /// changes the regulator's carries these as zero.
        static constexpr uint32_t commands = 0x8000'0017u;
    };

    /// Configuration register 1 (15.12.4).
    struct Cfgr1 {
        static constexpr Field dmaen{"DMAEN", 0, 1, off};
        static constexpr Field dmacfg{"DMACFG", 1, 1, off};          ///< 0 = one shot, 1 = circular
        static constexpr Field scandir{"SCANDIR", 2, 1, off};        ///< the bitmap's scan: 1 = from the highest channel
        static constexpr Field res{"RES", 3, 2, off};                ///< 12, 10, 8, 6 bits
        static constexpr Field align{"ALIGN", 5, 1, off};            ///< 1 = left
        static constexpr Field extsel{"EXTSEL", 6, 3, off};
        static constexpr Field exten{"EXTEN", 10, 2, off};
        static constexpr Field ovrmod{"OVRMOD", 12, 1, off};         ///< 0 = keep the old data, 1 = the new
        static constexpr Field cont{"CONT", 13, 1, off};
        static constexpr Field wait{"WAIT", 14, 1, off};
        static constexpr Field autoff{"AUTOFF", 15, 1, off};
        static constexpr Field discen{"DISCEN", 16, 1, off};
        static constexpr Field chselrmod{"CHSELRMOD", 21, 1, off};   ///< which of CHSELR's two readings holds
        static constexpr Field awd1sgl{"AWD1SGL", 22, 1, off};
        static constexpr Field awd1en{"AWD1EN", 23, 1, off};
        static constexpr Field awd1ch{"AWD1CH", 26, 5, off};
        static constexpr Field fields[]{dmaen, dmacfg, scandir, res,    align,     extsel,  exten,  ovrmod,
                                        cont,  wait,   autoff,  discen, chselrmod, awd1sgl, awd1en, awd1ch};
        static constexpr Register reg{"CFGR1", 0x0C, 0x0000'0000, fields};
    };

    /// Configuration register 2 (15.12.5).
    struct Cfgr2 {
        static constexpr Field ovse{"OVSE", 0, 1, off};
        static constexpr Field ovsr{"OVSR", 2, 3, off};              ///< 2 to the power of this field plus one
        static constexpr Field ovss{"OVSS", 5, 4, off};              ///< 0 to 8 bits to the right
        static constexpr Field tovs{"TOVS", 9, 1, off};
        static constexpr Field lftrig{"LFTRIG", 29, 1, off};
        static constexpr Field ckmode{"CKMODE", 30, 2, disabled};    ///< 0 = the kernel clock, 1, 2, 3 = PCLK / 2, 4, 1
        static constexpr Field fields[]{ovse, ovsr, ovss, tovs, lftrig, ckmode};
        static constexpr Register reg{"CFGR2", 0x10, 0x0000'0000, fields};
    };

    /// Sampling time register (15.12.6): two times, and which of them each
    /// channel takes.
    struct Smpr {
        static constexpr Field smp1{"SMP1", 0, 3, idle};
        static constexpr Field smp2{"SMP2", 4, 3, idle};
        static constexpr Field smpsel{"SMPSEL", 8, 19, idle};        ///< a bit a channel: 1 = SMP2
        static constexpr Field fields[]{smp1, smp2, smpsel};
        static constexpr Register reg{"SMPR", 0x14, 0x0000'0000, fields};
    };

    /// The three watchdogs' thresholds (15.12.7, 15.12.8, 15.12.11), which
    /// may move while the converter runs (15.7.4).
    struct Awd1tr {
        static constexpr Field lt{"LT1", 0, 12};
        static constexpr Field ht{"HT1", 16, 12};
        static constexpr Field fields[]{lt, ht};
        static constexpr Register reg{"AWD1TR", 0x20, 0x0FFF'0000, fields};
    };
    struct Awd2tr {
        static constexpr Field lt{"LT2", 0, 12};
        static constexpr Field ht{"HT2", 16, 12};
        static constexpr Field fields[]{lt, ht};
        static constexpr Register reg{"AWD2TR", 0x24, 0x0FFF'0000, fields};
    };
    struct Awd3tr {
        static constexpr Field lt{"LT3", 0, 12};
        static constexpr Field ht{"HT3", 16, 12};
        static constexpr Field fields[]{lt, ht};
        static constexpr Register reg{"AWD3TR", 0x2C, 0x0FFF'0000, fields};
    };

    /// Channel selection register, a bit a channel (15.12.9).
    struct Chselr {
        static constexpr Field chsel{"CHSEL", 0, 19, idle};
        static constexpr Field fields[]{chsel};
        static constexpr Register reg{"CHSELR", 0x28, 0x0000'0000, fields};
    };

    /// The same register as the list of eight (15.12.10): channels 0 to 14,
    /// 15 where the list ends.
    struct ChselrList {
        static constexpr Field sq1{"SQ1", 0, 4, idle};
        static constexpr Field sq2{"SQ2", 4, 4, idle};
        static constexpr Field sq3{"SQ3", 8, 4, idle};
        static constexpr Field sq4{"SQ4", 12, 4, idle};
        static constexpr Field sq5{"SQ5", 16, 4, idle};
        static constexpr Field sq6{"SQ6", 20, 4, idle};
        static constexpr Field sq7{"SQ7", 24, 4, idle};
        static constexpr Field sq8{"SQ8", 28, 4, idle};
        static constexpr Field fields[]{sq1, sq2, sq3, sq4, sq5, sq6, sq7, sq8};
        static constexpr Register reg{"CHSELR", 0x28, 0x0000'0000, fields, {}, "list"};
        static constexpr uint8_t slots = 8;
        static constexpr uint32_t end = 15;   ///< the code that ends a list
    };

    /// Data register (15.12.12): the last result, and after a calibration
    /// its factor in the low seven bits.
    struct Dr {
        static constexpr Field data{"DATA", 0, 16, Access::r};
        static constexpr Field fields[]{data};
        static constexpr Register reg{"DR", 0x40, 0x0000'0000, fields};
    };

    /// The channels the second and the third watchdog guard (15.12.13,
    /// 15.12.14). No bit: that watchdog is off.
    struct Awd2cr {
        static constexpr Field ch{"AWD2CH", 0, 19, off};
        static constexpr Field fields[]{ch};
        static constexpr Register reg{"AWD2CR", 0xA0, 0x0000'0000, fields};
    };
    struct Awd3cr {
        static constexpr Field ch{"AWD3CH", 0, 19, off};
        static constexpr Field fields[]{ch};
        static constexpr Register reg{"AWD3CR", 0xA4, 0x0000'0000, fields};
    };

    /// Calibration factor (15.12.15).
    struct Calfact {
        static constexpr Field calfact{"CALFACT", 0, 7};
        static constexpr Field fields[]{calfact};
        static constexpr Register reg{"CALFACT", 0xB4, 0x0000'0000, fields};
    };

    /// Common configuration register (15.12.16).
    struct Ccr {
        static constexpr Field presc{"PRESC", 18, 4, disabled};      ///< the kernel clock's divider
        static constexpr Field vrefen{"VREFEN", 22, 1, idle};
        static constexpr Field tsen{"TSEN", 23, 1, idle};
        static constexpr Field vbaten{"VBATEN", 24, 1, idle};
        static constexpr Field fields[]{presc, vrefen, tsen, vbaten};
        static constexpr Register reg{"CCR", 0x308, 0x0000'0000, fields};
    };

    static constexpr Register registers[]{Isr::reg,    Ier::reg,    Cr::reg,     Cfgr1::reg,      Cfgr2::reg,
                                          Smpr::reg,   Awd1tr::reg, Awd2tr::reg, Chselr::reg,     ChselrList::reg,
                                          Awd3tr::reg, Dr::reg,     Awd2cr::reg, Awd3cr::reg,     Calfact::reg,
                                          Ccr::reg};
    static constexpr RegisterBlock block{"adc_v2", 0x30C, registers};
    static_assert(well_formed(block));

    /// The block as memory lays it out, over any register word.
    template <typename Word>
    struct Block {
        Word ISR, IER, CR, CFGR1, CFGR2, SMPR, reserved18[2], AWD1TR, AWD2TR, CHSELR, AWD3TR, reserved30[4], DR,
            reserved44[23], AWD2CR, AWD3CR, reservedA8[3], CALFACT, reservedB8[148], CCR;
    };
};

static_assert(sizeof(AdcV2Regs::Block<MmioWord>) == AdcV2Regs::block.size);
static_assert(offsetof(AdcV2Regs::Block<MmioWord>, CHSELR) == AdcV2Regs::Chselr::reg.offset);
static_assert(offsetof(AdcV2Regs::Block<MmioWord>, DR) == AdcV2Regs::Dr::reg.offset);
static_assert(offsetof(AdcV2Regs::Block<MmioWord>, AWD2CR) == AdcV2Regs::Awd2cr::reg.offset);
static_assert(offsetof(AdcV2Regs::Block<MmioWord>, CALFACT) == AdcV2Regs::Calfact::reg.offset);

} // namespace brio
