/*
 * adc_common_v3.hpp
 *
 * The registers a block of ST's ADC, version 3, holds once for all its
 * converters: the clock's divider, the switches of the internal inputs,
 * the dual mode, and the flags and the data of a pair read in one word.
 * The converter itself is regs/adc_v3.hpp. The STM32G4 and the STM32H5
 * carry it, 0x300 above the block's first converter.
 *
 * The source is the manual, read in two copies that agree: RM0481 Rev 5
 * section 28.7 (STM32H5) and RM0440 Rev 9 section 21.8 (STM32G4). Section
 * numbers below are RM0481's. The STM32G4's manual calls TSEN VSENSESEL
 * and VBATEN VBATSEL; the bits and their meaning are the same.
 *
 * The fields of CCR may be written only while the converters of the block
 * are disabled (the mode, the delay, the clock) or not converting (the
 * DMA). The bits that say so stand in the converters' own CR, outside this
 * block, so no lock here can name them: the driver asks and the model
 * counts.
 */

#pragma once

#include <stddef.h>

#include "util/register.hpp"

namespace brio {

struct AdcCommonV3Regs {
    /// Common status register (28.7.1): the two ISRs of a pair side by side,
    /// read only.
    struct Csr {
        static constexpr Field adrdy_mst{"ADRDY_MST", 0, 1, Access::r};
        static constexpr Field eosmp_mst{"EOSMP_MST", 1, 1, Access::r};
        static constexpr Field eoc_mst{"EOC_MST", 2, 1, Access::r};
        static constexpr Field eos_mst{"EOS_MST", 3, 1, Access::r};
        static constexpr Field ovr_mst{"OVR_MST", 4, 1, Access::r};
        static constexpr Field jeoc_mst{"JEOC_MST", 5, 1, Access::r};
        static constexpr Field jeos_mst{"JEOS_MST", 6, 1, Access::r};
        static constexpr Field awd1_mst{"AWD1_MST", 7, 1, Access::r};
        static constexpr Field awd2_mst{"AWD2_MST", 8, 1, Access::r};
        static constexpr Field awd3_mst{"AWD3_MST", 9, 1, Access::r};
        static constexpr Field jqovf_mst{"JQOVF_MST", 10, 1, Access::r};
        static constexpr Field adrdy_slv{"ADRDY_SLV", 16, 1, Access::r};
        static constexpr Field eosmp_slv{"EOSMP_SLV", 17, 1, Access::r};
        static constexpr Field eoc_slv{"EOC_SLV", 18, 1, Access::r};
        static constexpr Field eos_slv{"EOS_SLV", 19, 1, Access::r};
        static constexpr Field ovr_slv{"OVR_SLV", 20, 1, Access::r};
        static constexpr Field jeoc_slv{"JEOC_SLV", 21, 1, Access::r};
        static constexpr Field jeos_slv{"JEOS_SLV", 22, 1, Access::r};
        static constexpr Field awd1_slv{"AWD1_SLV", 23, 1, Access::r};
        static constexpr Field awd2_slv{"AWD2_SLV", 24, 1, Access::r};
        static constexpr Field awd3_slv{"AWD3_SLV", 25, 1, Access::r};
        static constexpr Field jqovf_slv{"JQOVF_SLV", 26, 1, Access::r};
        static constexpr Field fields[]{adrdy_mst, eosmp_mst, eoc_mst,  eos_mst,  ovr_mst,   jeoc_mst,  jeos_mst, awd1_mst,
                                        awd2_mst,  awd3_mst,  jqovf_mst, adrdy_slv, eosmp_slv, eoc_slv, eos_slv,  ovr_slv,
                                        jeoc_slv,  jeos_slv,  awd1_slv, awd2_slv, awd3_slv,  jqovf_slv};
        static constexpr Register reg{"CSR", 0x00, 0x0000'0000, fields};
    };

    /// Common control register (28.7.2).
    struct Ccr {
        static constexpr Field dual{"DUAL", 0, 5};
        static constexpr Field delay{"DELAY", 8, 4};         ///< the two samplings of the interleaved mode
        static constexpr Field dmacfg{"DMACFG", 13};
        static constexpr Field mdma{"MDMA", 14, 2};          ///< the pair's data through CDR
        static constexpr Field ckmode{"CKMODE", 16, 2};      ///< 0 = the kernel clock, else HCLK / 1, 2, 4
        static constexpr Field presc{"PRESC", 18, 4};        ///< the kernel clock's divider
        static constexpr Field vrefen{"VREFEN", 22};
        static constexpr Field tsen{"TSEN", 23};
        static constexpr Field vbaten{"VBATEN", 24};
        static constexpr Field fields[]{dual, delay, dmacfg, mdma, ckmode, presc, vrefen, tsen, vbaten};
        static constexpr Register reg{"CCR", 0x08, 0x0000'0000, fields};
    };

    /// Common data register of the dual mode (28.7.3).
    struct Cdr {
        static constexpr Field rdata_mst{"RDATA_MST", 0, 16, Access::r};
        static constexpr Field rdata_slv{"RDATA_SLV", 16, 16, Access::r};
        static constexpr Field fields[]{rdata_mst, rdata_slv};
        static constexpr Register reg{"CDR", 0x0C, 0x0000'0000, fields};
    };

    static constexpr Register registers[]{Csr::reg, Ccr::reg, Cdr::reg};
    static constexpr RegisterBlock block{"adc_common_v3", 0x10, registers};
    static_assert(well_formed(block));

    /// The block as memory lays it out, over any register word.
    template <typename Word>
    struct Block {
        Word CSR, reserved04, CCR, CDR;
    };
};

static_assert(sizeof(AdcCommonV3Regs::Block<MmioWord>) == AdcCommonV3Regs::block.size);
static_assert(offsetof(AdcCommonV3Regs::Block<MmioWord>, CCR) == AdcCommonV3Regs::Ccr::reg.offset);

} // namespace brio
