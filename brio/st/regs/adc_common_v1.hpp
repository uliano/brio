/*
 * adc_common_v1.hpp
 *
 * The registers ST's ADC, version 1, holds once for all the converters of
 * a chip: the clock's divider, the switches of the internal inputs, the
 * dual and the triple modes, and the flags and the data of converters that
 * work together. The converter itself is regs/adc_v1.hpp. The STM32F4
 * carries it, 0x300 above its first converter.
 *
 * The source is the manual: RM0090 Rev 22 sections 13.13.15 to 13.13.17
 * (STM32F405 class, STM32F42x, STM32F43x) and RM0390 Rev 6 under the same
 * numbers (STM32F446), which agree. Section numbers below are RM0090's. The
 * manual of a chip with one converter, RM0383 Rev 4 (STM32F411), describes
 * in 11.12.15 the control register alone, with the divider and the two
 * switches, and calls the rest of it reserved: the modes and their DMA are
 * nobody's there, and the driver refuses them where there is no second
 * converter.
 */

#pragma once

#include <stddef.h>

#include "util/register.hpp"

namespace brio {

struct AdcCommonV1Regs {
    /// Common status register (13.13.15): the converters' SRs side by side,
    /// read only. A flag is cleared in its own SR.
    struct Csr {
        static constexpr Field awd1{"AWD1", 0, 1, Access::r};
        static constexpr Field eoc1{"EOC1", 1, 1, Access::r};
        static constexpr Field jeoc1{"JEOC1", 2, 1, Access::r};
        static constexpr Field jstrt1{"JSTRT1", 3, 1, Access::r};
        static constexpr Field strt1{"STRT1", 4, 1, Access::r};
        static constexpr Field ovr1{"OVR1", 5, 1, Access::r};
        static constexpr Field awd2{"AWD2", 8, 1, Access::r};
        static constexpr Field eoc2{"EOC2", 9, 1, Access::r};
        static constexpr Field jeoc2{"JEOC2", 10, 1, Access::r};
        static constexpr Field jstrt2{"JSTRT2", 11, 1, Access::r};
        static constexpr Field strt2{"STRT2", 12, 1, Access::r};
        static constexpr Field ovr2{"OVR2", 13, 1, Access::r};
        static constexpr Field awd3{"AWD3", 16, 1, Access::r};
        static constexpr Field eoc3{"EOC3", 17, 1, Access::r};
        static constexpr Field jeoc3{"JEOC3", 18, 1, Access::r};
        static constexpr Field jstrt3{"JSTRT3", 19, 1, Access::r};
        static constexpr Field strt3{"STRT3", 20, 1, Access::r};
        static constexpr Field ovr3{"OVR3", 21, 1, Access::r};
        static constexpr Field fields[]{awd1, eoc1, jeoc1, jstrt1, strt1, ovr1, awd2, eoc2, jeoc2,
                                        jstrt2, strt2, ovr2, awd3, eoc3, jeoc3, jstrt3, strt3, ovr3};
        static constexpr Register reg{"CSR", 0x00, 0x0000'0000, fields};
    };

    /// Common control register (13.13.16).
    struct Ccr {
        static constexpr Field multi{"MULTI", 0, 5};       ///< who works with whom, and how
        static constexpr Field delay{"DELAY", 8, 4};       ///< between two samplings, interleaved: 5 cycles and up
        static constexpr Field dds{"DDS", 13};             ///< CR2.DDS for the common request
        static constexpr Field dma{"DMA", 14, 2};          ///< the common data's requests
        static constexpr Field adcpre{"ADCPRE", 16, 2};    ///< PCLK2 / 2, 4, 6, 8
        static constexpr Field vbate{"VBATE", 22};
        static constexpr Field tsvrefe{"TSVREFE", 23};     ///< the sensor and VREFINT, together
        static constexpr Field fields[]{multi, delay, dds, dma, adcpre, vbate, tsvrefe};
        static constexpr Register reg{"CCR", 0x04, 0x0000'0000, fields};
    };

    /// Common regular data (13.13.17).
    struct Cdr {
        static constexpr Field data1{"DATA1", 0, 16, Access::r};
        static constexpr Field data2{"DATA2", 16, 16, Access::r};
        static constexpr Field fields[]{data1, data2};
        static constexpr Register reg{"CDR", 0x08, 0x0000'0000, fields};
    };

    static constexpr Register registers[]{Csr::reg, Ccr::reg, Cdr::reg};
    static constexpr RegisterBlock block{"adc_common_v1", 0x0C, registers};
    static_assert(well_formed(block));

    /// The block as memory lays it out, over any register word.
    template <typename Word>
    struct Block {
        Word CSR, CCR, CDR;
    };
};

static_assert(sizeof(AdcCommonV1Regs::Block<MmioWord>) == AdcCommonV1Regs::block.size);
static_assert(offsetof(AdcCommonV1Regs::Block<MmioWord>, CDR) == AdcCommonV1Regs::Cdr::reg.offset);

} // namespace brio
