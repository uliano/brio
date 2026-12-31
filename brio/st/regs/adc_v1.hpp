/*
 * adc_v1.hpp
 *
 * The registers of one converter of ST's ADC, version 1: the one whose
 * whole state is a status register, two control registers and the two
 * sequences, that is powered by one bit and has nothing to calibrate. The
 * STM32F4 carries it, up to three of them. What the converters of a chip
 * share (the clock's divider, the internal inputs, the modes in which they
 * work together) is a second block, regs/adc_common_v1.hpp. This file is
 * the description the driver (brio/st/adc_v1.hpp), the host's model
 * (brio/host/sim_adc_v1.hpp) and the bench suite are written against, in
 * the words of util/register.hpp.
 *
 * The source is the manual, read in three copies: RM0090 Rev 22 sections
 * 13.13.1 to 13.13.14 (STM32F405 class, STM32F42x, STM32F43x), RM0390
 * Rev 6 under the same numbers (STM32F446) and RM0383 Rev 4 sections
 * 11.12.1 to 11.12.14 (STM32F411). Section numbers below are RM0090's. The
 * three print the same registers. The device headers and the SVD files were
 * compared with this description field by field (test/st_registers says
 * how, and lists where one of them disagrees and which source is right).
 *
 * No field carries a lock: the chapter freezes no register while the
 * converter runs. It has three rules in words instead, which are the
 * driver's to keep and the model's to count: a sequence register written
 * during a conversion resets that conversion (13.3.3); the sampling time of a
 * channel stays as it is while that channel is sampled (13.13.4); a
 * conversion starts only with ADON set (13.13.3). "The peripheral registers
 * must be written at word level" (13.13).
 */

#pragma once

#include <stddef.h>

#include "util/register.hpp"

namespace brio {

struct AdcV1Regs {
    /// Status register (13.13.1). A flag falls to a zero written over it,
    /// EOC to a read of DR too.
    struct Sr {
        static constexpr Field awd{"AWD", 0, 1, Access::rc_w0};
        static constexpr Field eoc{"EOC", 1, 1, Access::rc_w0};
        static constexpr Field jeoc{"JEOC", 2, 1, Access::rc_w0};
        static constexpr Field jstrt{"JSTRT", 3, 1, Access::rc_w0};
        static constexpr Field strt{"STRT", 4, 1, Access::rc_w0};
        static constexpr Field ovr{"OVR", 5, 1, Access::rc_w0};
        static constexpr Field fields[]{awd, eoc, jeoc, jstrt, strt, ovr};
        static constexpr Register reg{"SR", 0x00, 0x0000'0000, fields};
    };

    /// Control register 1 (13.13.2): the interrupts, the watchdog, how the
    /// two sequences are walked, the resolution.
    struct Cr1 {
        static constexpr Field awdch{"AWDCH", 0, 5};       ///< the one channel watched, with AWDSGL
        static constexpr Field eocie{"EOCIE", 5};
        static constexpr Field awdie{"AWDIE", 6};
        static constexpr Field jeocie{"JEOCIE", 7};
        static constexpr Field scan{"SCAN", 8};
        static constexpr Field awdsgl{"AWDSGL", 9};
        static constexpr Field jauto{"JAUTO", 10};
        static constexpr Field discen{"DISCEN", 11};
        static constexpr Field jdiscen{"JDISCEN", 12};
        static constexpr Field discnum{"DISCNUM", 13, 3};  ///< ranks a trigger, less one
        static constexpr Field jawden{"JAWDEN", 22};
        static constexpr Field awden{"AWDEN", 23};
        static constexpr Field res{"RES", 24, 2};          ///< 12, 10, 8, 6 bits
        static constexpr Field ovrie{"OVRIE", 26};
        static constexpr Field fields[]{awdch,  eocie,   awdie,   jeocie, scan,  awdsgl, jauto,
                                        discen, jdiscen, discnum, jawden, awden, res,    ovrie};
        static constexpr Register reg{"CR1", 0x04, 0x0000'0000, fields};
    };

    /// Control register 2 (13.13.3): the power, the starts, the triggers, the
    /// DMA. The two software starts are set by software and cleared by the
    /// hardware when the conversion starts.
    struct Cr2 {
        static constexpr Field adon{"ADON", 0};
        static constexpr Field cont{"CONT", 1};
        static constexpr Field dma{"DMA", 8};
        static constexpr Field dds{"DDS", 9};              ///< requests past the DMA's last transfer
        static constexpr Field eocs{"EOCS", 10};           ///< EOC at each conversion, not at the sequence's end
        static constexpr Field align{"ALIGN", 11};         ///< left
        static constexpr Field jextsel{"JEXTSEL", 16, 4};
        static constexpr Field jexten{"JEXTEN", 20, 2};
        static constexpr Field jswstart{"JSWSTART", 22};
        static constexpr Field extsel{"EXTSEL", 24, 4};
        static constexpr Field exten{"EXTEN", 28, 2};
        static constexpr Field swstart{"SWSTART", 30};
        static constexpr Field fields[]{adon,    cont,   dma,      dds,    eocs,  align,
                                        jextsel, jexten, jswstart, extsel, exten, swstart};
        static constexpr Register reg{"CR2", 0x08, 0x0000'0000, fields};
    };

    /// Sample time register 1 (13.13.4): channels 10 to 18, three bits each.
    struct Smpr1 {
        static constexpr Field smp10{"SMP10", 0, 3};
        static constexpr Field smp11{"SMP11", 3, 3};
        static constexpr Field smp12{"SMP12", 6, 3};
        static constexpr Field smp13{"SMP13", 9, 3};
        static constexpr Field smp14{"SMP14", 12, 3};
        static constexpr Field smp15{"SMP15", 15, 3};
        static constexpr Field smp16{"SMP16", 18, 3};
        static constexpr Field smp17{"SMP17", 21, 3};
        static constexpr Field smp18{"SMP18", 24, 3};
        static constexpr Field fields[]{smp10, smp11, smp12, smp13, smp14, smp15, smp16, smp17, smp18};
        static constexpr Register reg{"SMPR1", 0x0C, 0x0000'0000, fields};
    };

    /// Sample time register 2 (13.13.5): channels 0 to 9.
    struct Smpr2 {
        static constexpr Field smp0{"SMP0", 0, 3};
        static constexpr Field smp1{"SMP1", 3, 3};
        static constexpr Field smp2{"SMP2", 6, 3};
        static constexpr Field smp3{"SMP3", 9, 3};
        static constexpr Field smp4{"SMP4", 12, 3};
        static constexpr Field smp5{"SMP5", 15, 3};
        static constexpr Field smp6{"SMP6", 18, 3};
        static constexpr Field smp7{"SMP7", 21, 3};
        static constexpr Field smp8{"SMP8", 24, 3};
        static constexpr Field smp9{"SMP9", 27, 3};
        static constexpr Field fields[]{smp0, smp1, smp2, smp3, smp4, smp5, smp6, smp7, smp8, smp9};
        static constexpr Register reg{"SMPR2", 0x10, 0x0000'0000, fields};
    };

    /// Injected data offsets (13.13.6): what is subtracted from the raw
    /// result that goes to the data register of the same number.
    struct Jofr {
        static constexpr Field joffset{"JOFFSET", 0, 12};
        static constexpr Field fields[]{joffset};
        static constexpr Register reg{"JOFR", 0x14, 0x0000'0000, fields, Repeat{4, 0x04, 1}};
    };

    /// The watchdog's thresholds (13.13.7, 13.13.8), writable at any time.
    struct Htr {
        static constexpr Field ht{"HT", 0, 12};
        static constexpr Field fields[]{ht};
        static constexpr Register reg{"HTR", 0x24, 0x0000'0FFF, fields};
    };
    struct Ltr {
        static constexpr Field lt{"LT", 0, 12};
        static constexpr Field fields[]{lt};
        static constexpr Register reg{"LTR", 0x28, 0x0000'0000, fields};
    };

    /// Regular sequence registers (13.13.9 to 13.13.11): the first rank in
    /// SQR3, the length beside the last ones in SQR1.
    struct Sqr1 {
        static constexpr Field sq13{"SQ13", 0, 5};
        static constexpr Field sq14{"SQ14", 5, 5};
        static constexpr Field sq15{"SQ15", 10, 5};
        static constexpr Field sq16{"SQ16", 15, 5};
        static constexpr Field l{"L", 20, 4};              ///< the length less one
        static constexpr Field fields[]{sq13, sq14, sq15, sq16, l};
        static constexpr Register reg{"SQR1", 0x2C, 0x0000'0000, fields};
    };
    struct Sqr2 {
        static constexpr Field sq7{"SQ7", 0, 5};
        static constexpr Field sq8{"SQ8", 5, 5};
        static constexpr Field sq9{"SQ9", 10, 5};
        static constexpr Field sq10{"SQ10", 15, 5};
        static constexpr Field sq11{"SQ11", 20, 5};
        static constexpr Field sq12{"SQ12", 25, 5};
        static constexpr Field fields[]{sq7, sq8, sq9, sq10, sq11, sq12};
        static constexpr Register reg{"SQR2", 0x30, 0x0000'0000, fields};
    };
    struct Sqr3 {
        static constexpr Field sq1{"SQ1", 0, 5};
        static constexpr Field sq2{"SQ2", 5, 5};
        static constexpr Field sq3{"SQ3", 10, 5};
        static constexpr Field sq4{"SQ4", 15, 5};
        static constexpr Field sq5{"SQ5", 20, 5};
        static constexpr Field sq6{"SQ6", 25, 5};
        static constexpr Field fields[]{sq1, sq2, sq3, sq4, sq5, sq6};
        static constexpr Register reg{"SQR3", 0x34, 0x0000'0000, fields};
    };

    /// Injected sequence register (13.13.12). A sequence shorter than four
    /// is converted from the LAST fields: with JL = 0 the one channel is JSQ4.
    struct Jsqr {
        static constexpr Field jsq1{"JSQ1", 0, 5};
        static constexpr Field jsq2{"JSQ2", 5, 5};
        static constexpr Field jsq3{"JSQ3", 10, 5};
        static constexpr Field jsq4{"JSQ4", 15, 5};
        static constexpr Field jl{"JL", 20, 2};            ///< the length less one
        static constexpr Field fields[]{jsq1, jsq2, jsq3, jsq4, jl};
        static constexpr Register reg{"JSQR", 0x38, 0x0000'0000, fields};
    };

    /// Injected data (13.13.13), signed once an offset is subtracted.
    struct Jdr {
        static constexpr Field jdata{"JDATA", 0, 16, Access::r};
        static constexpr Field fields[]{jdata};
        static constexpr Register reg{"JDR", 0x3C, 0x0000'0000, fields, Repeat{4, 0x04, 1}};
    };

    /// Regular data (13.13.14): one datum, the last converted.
    struct Dr {
        static constexpr Field data{"DATA", 0, 16, Access::r};
        static constexpr Field fields[]{data};
        static constexpr Register reg{"DR", 0x4C, 0x0000'0000, fields};
    };

    static constexpr Register registers[]{Sr::reg,   Cr1::reg, Cr2::reg, Smpr1::reg, Smpr2::reg, Jofr::reg, Htr::reg, Ltr::reg,
                                          Sqr1::reg, Sqr2::reg, Sqr3::reg, Jsqr::reg, Jdr::reg, Dr::reg};
    static constexpr RegisterBlock block{"adc_v1", 0x50, registers};
    static_assert(well_formed(block));

    /// The block as memory lays it out, over any register word.
    template <typename Word>
    struct Block {
        Word SR, CR1, CR2, SMPR1, SMPR2;
        Word JOFR[4];
        Word HTR, LTR, SQR1, SQR2, SQR3, JSQR;
        Word JDR[4];
        Word DR;
    };
};

static_assert(sizeof(AdcV1Regs::Block<MmioWord>) == AdcV1Regs::block.size);
static_assert(offsetof(AdcV1Regs::Block<MmioWord>, HTR) == AdcV1Regs::Htr::reg.offset);
static_assert(offsetof(AdcV1Regs::Block<MmioWord>, JSQR) == AdcV1Regs::Jsqr::reg.offset);
static_assert(offsetof(AdcV1Regs::Block<MmioWord>, DR) == AdcV1Regs::Dr::reg.offset);

} // namespace brio
