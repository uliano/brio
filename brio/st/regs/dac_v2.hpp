/*
 * dac_v2.hpp
 *
 * The registers of ST's digital-to-analog converter, version 2: two
 * channels of twelve bits, each with holding registers in three formats, a
 * trigger, a wave generator and a DMA request, and an output buffer that a
 * bit of CR switches off. The STM32F4 carries it, and brio/st/dac_v2.hpp
 * drives it.
 *
 * The source is the manual: RM0090 Rev 22 section 14.5 (the same chapter is
 * RM0390's 14 and RM0386's 15). The device headers and the SVD files were
 * compared with it field by field (test/st_registers).
 *
 * The locks are the manual's words: TSELx "cannot be changed when the ENx
 * bit is set" (14.3.6) and MAMPx "must be configured before enabling the
 * DAC, otherwise they cannot be changed" (14.3.9).
 *
 * Everything of channel 2 sits sixteen bits above channel 1's in the
 * registers the two share, which the last lines here assert and the driver
 * relies on.
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include "util/register.hpp"

namespace brio {

struct DacV2Regs {
    static constexpr Lock enabled1{"EN1", 0x00, 1u << 0};
    static constexpr Lock enabled2{"EN2", 0x00, 1u << 16};

    /// Control register (14.5.1): one half per channel. WAVE's code 3 means the
    /// triangle as 2 does.
    struct Cr {
        static constexpr Field en1{"EN1", 0};
        static constexpr Field boff1{"BOFF1", 1};   ///< 1 switches the output buffer OFF
        static constexpr Field ten1{"TEN1", 2};
        static constexpr Field tsel1{"TSEL1", 3, 3, enabled1};
        static constexpr Field wave1{"WAVE1", 6, 2};
        static constexpr Field mamp1{"MAMP1", 8, 4, enabled1};
        static constexpr Field dmaen1{"DMAEN1", 12};
        static constexpr Field dmaudrie1{"DMAUDRIE1", 13};
        static constexpr Field en2{"EN2", 16};
        static constexpr Field boff2{"BOFF2", 17};   ///< 1 switches the output buffer OFF
        static constexpr Field ten2{"TEN2", 18};
        static constexpr Field tsel2{"TSEL2", 19, 3, enabled2};
        static constexpr Field wave2{"WAVE2", 22, 2};
        static constexpr Field mamp2{"MAMP2", 24, 4, enabled2};
        static constexpr Field dmaen2{"DMAEN2", 28};
        static constexpr Field dmaudrie2{"DMAUDRIE2", 29};
        static constexpr Field fields[]{en1, boff1, ten1, tsel1, wave1, mamp1, dmaen1, dmaudrie1, en2, boff2, ten2,
                                        tsel2, wave2, mamp2, dmaen2, dmaudrie2};
        static constexpr Register reg{"CR", 0x00, 0x0000, fields};

        /// WAVE's codes.
        static constexpr uint32_t no_wave = 0, noise = 1, triangle = 2;
    };

    /// Software trigger register (14.5.2). The block clears a bit once the
    /// output register is loaded.
    struct Swtrigr {
        static constexpr Field swtrig1{"SWTRIG1", 0, 1, Access::w};
        static constexpr Field swtrig2{"SWTRIG2", 1, 1, Access::w};
        static constexpr Field fields[]{swtrig1, swtrig2};
        static constexpr Register reg{"SWTRIGR", 0x04, 0x0000, fields};
    };

    /// Channel 1's holding register (14.5.3): twelve bits, right-aligned.
    struct Dhr12r1 {
        static constexpr Field data{"DACC1DHR", 0, 12};
        static constexpr Field fields[]{data};
        static constexpr Register reg{"DHR12R1", 0x08, 0x0000, fields};
    };

    /// Channel 1's holding register (14.5.4): twelve bits, left-aligned.
    struct Dhr12l1 {
        static constexpr Field data{"DACC1DHR", 4, 12};
        static constexpr Field fields[]{data};
        static constexpr Register reg{"DHR12L1", 0x0C, 0x0000, fields};
    };

    /// Channel 1's holding register (14.5.5): eight bits, the upper eight of the twelve.
    struct Dhr8r1 {
        static constexpr Field data{"DACC1DHR", 0, 8};
        static constexpr Field fields[]{data};
        static constexpr Register reg{"DHR8R1", 0x10, 0x0000, fields};
    };

    /// Channel 2's holding register (14.5.6): twelve bits, right-aligned.
    struct Dhr12r2 {
        static constexpr Field data{"DACC2DHR", 0, 12};
        static constexpr Field fields[]{data};
        static constexpr Register reg{"DHR12R2", 0x14, 0x0000, fields};
    };

    /// Channel 2's holding register (14.5.7): twelve bits, left-aligned.
    struct Dhr12l2 {
        static constexpr Field data{"DACC2DHR", 4, 12};
        static constexpr Field fields[]{data};
        static constexpr Register reg{"DHR12L2", 0x18, 0x0000, fields};
    };

    /// Channel 2's holding register (14.5.8): eight bits, the upper eight of the twelve.
    struct Dhr8r2 {
        static constexpr Field data{"DACC2DHR", 0, 8};
        static constexpr Field fields[]{data};
        static constexpr Register reg{"DHR8R2", 0x1C, 0x0000, fields};
    };

    /// Both channels in one word (14.5.9), right-aligned.
    struct Dhr12rd {
        static constexpr Field data1{"DACC1DHR", 0, 12};
        static constexpr Field data2{"DACC2DHR", 16, 12};
        static constexpr Field fields[]{data1, data2};
        static constexpr Register reg{"DHR12RD", 0x20, 0x0000, fields};
    };

    /// Both channels in one word (14.5.10), left-aligned.
    struct Dhr12ld {
        static constexpr Field data1{"DACC1DHR", 4, 12};
        static constexpr Field data2{"DACC2DHR", 20, 12};
        static constexpr Field fields[]{data1, data2};
        static constexpr Register reg{"DHR12LD", 0x24, 0x0000, fields};
    };

    /// Both channels in one word (14.5.11), eight bits each.
    struct Dhr8rd {
        static constexpr Field data1{"DACC1DHR", 0, 8};
        static constexpr Field data2{"DACC2DHR", 8, 8};
        static constexpr Field fields[]{data1, data2};
        static constexpr Register reg{"DHR8RD", 0x28, 0x0000, fields};
    };

    /// Channel 1's output register (14.5.12): what the converter converts.
    struct Dor1 {
        static constexpr Field data{"DACC1DOR", 0, 12, Access::r};
        static constexpr Field fields[]{data};
        static constexpr Register reg{"DOR1", 0x2C, 0x0000, fields};
    };

    /// Channel 2's output register (14.5.13): what the converter converts.
    struct Dor2 {
        static constexpr Field data{"DACC2DOR", 0, 12, Access::r};
        static constexpr Field fields[]{data};
        static constexpr Register reg{"DOR2", 0x30, 0x0000, fields};
    };

    /// Status register (14.5.14).
    struct Sr {
        static constexpr Field dmaudr1{"DMAUDR1", 13, 1, Access::rc_w1};
        static constexpr Field dmaudr2{"DMAUDR2", 29, 1, Access::rc_w1};
        static constexpr Field fields[]{dmaudr1, dmaudr2};
        static constexpr Register reg{"SR", 0x34, 0x0000, fields};
    };

    static constexpr Register registers[]{Cr::reg, Swtrigr::reg, Dhr12r1::reg, Dhr12l1::reg, Dhr8r1::reg,
                                          Dhr12r2::reg, Dhr12l2::reg, Dhr8r2::reg, Dhr12rd::reg, Dhr12ld::reg,
                                          Dhr8rd::reg, Dor1::reg, Dor2::reg, Sr::reg};
    static constexpr RegisterBlock block{"dac_v2", 0x38, registers};

    /// The block's map: `Word` is a memory-mapped register on a chip and a
    /// model's word on the host.
    template <typename Word>
    struct Block {
        Word CR;
        Word SWTRIGR;
        Word DHR12R1;
        Word DHR12L1;
        Word DHR8R1;
        Word DHR12R2;
        Word DHR12L2;
        Word DHR8R2;
        Word DHR12RD;
        Word DHR12LD;
        Word DHR8RD;
        Word DOR1;
        Word DOR2;
        Word SR;
    };
};

static_assert(well_formed(DacV2Regs::block));
static_assert(DacV2Regs::enabled1.mask == DacV2Regs::Cr::en1 &&
              DacV2Regs::enabled2.mask == DacV2Regs::Cr::en2);
static_assert(DacV2Regs::Cr::en2 == DacV2Regs::Cr::en1 << 16 &&
              DacV2Regs::Cr::ten2 == DacV2Regs::Cr::ten1 << 16 &&
              DacV2Regs::Cr::tsel2 == DacV2Regs::Cr::tsel1 << 16 &&
              DacV2Regs::Cr::wave2 == DacV2Regs::Cr::wave1 << 16 &&
              DacV2Regs::Cr::mamp2 == DacV2Regs::Cr::mamp1 << 16 &&
              DacV2Regs::Cr::dmaen2 == DacV2Regs::Cr::dmaen1 << 16 &&
              DacV2Regs::Cr::dmaudrie2 == DacV2Regs::Cr::dmaudrie1 << 16 &&
              DacV2Regs::Cr::boff2 == DacV2Regs::Cr::boff1 << 16 &&
              DacV2Regs::Sr::dmaudr2 == DacV2Regs::Sr::dmaudr1 << 16,
              "channel 2's fields are channel 1's, sixteen bits up");
static_assert(offsetof(DacV2Regs::Block<MmioWord>, SWTRIGR) == DacV2Regs::Swtrigr::reg.offset &&
                  offsetof(DacV2Regs::Block<MmioWord>, DHR12R1) == DacV2Regs::Dhr12r1::reg.offset &&
                  offsetof(DacV2Regs::Block<MmioWord>, DHR12L1) == DacV2Regs::Dhr12l1::reg.offset &&
                  offsetof(DacV2Regs::Block<MmioWord>, DHR8R1) == DacV2Regs::Dhr8r1::reg.offset &&
                  offsetof(DacV2Regs::Block<MmioWord>, DHR12R2) == DacV2Regs::Dhr12r2::reg.offset &&
                  offsetof(DacV2Regs::Block<MmioWord>, DHR12L2) == DacV2Regs::Dhr12l2::reg.offset &&
                  offsetof(DacV2Regs::Block<MmioWord>, DHR8R2) == DacV2Regs::Dhr8r2::reg.offset &&
                  offsetof(DacV2Regs::Block<MmioWord>, DHR12RD) == DacV2Regs::Dhr12rd::reg.offset &&
                  offsetof(DacV2Regs::Block<MmioWord>, DHR12LD) == DacV2Regs::Dhr12ld::reg.offset &&
                  offsetof(DacV2Regs::Block<MmioWord>, DHR8RD) == DacV2Regs::Dhr8rd::reg.offset &&
                  offsetof(DacV2Regs::Block<MmioWord>, DOR1) == DacV2Regs::Dor1::reg.offset &&
                  offsetof(DacV2Regs::Block<MmioWord>, DOR2) == DacV2Regs::Dor2::reg.offset &&
                  offsetof(DacV2Regs::Block<MmioWord>, SR) == DacV2Regs::Sr::reg.offset &&
                  sizeof(DacV2Regs::Block<MmioWord>) == DacV2Regs::block.size,
              "the map and the description put a register at one offset");

} // namespace brio
