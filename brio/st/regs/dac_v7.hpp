/*
 * dac_v7.hpp
 *
 * The registers of ST's digital-to-analog converter, version 7: version 6
 * (dac_v6.hpp) with a sawtooth generator, which has a second trigger of its
 * own and three registers more. The STM32G4 carries up to four of the block,
 * and brio/st/dac_v2.hpp drives it.
 *
 * The source is the manual: RM0440 Rev 9 section 22.7. The device
 * headers and the SVD files were compared with it field by field
 * (test/st_registers).
 *
 * The locks are the manual's words. TSELx "cannot be changed when the ENx
 * bit is set" (22.4.7); MAMPx "must be configured before enabling the DAC"
 * (22.4.10); CENx is written with ENx clear (22.7.1), and "when CENx bit is
 * set, it is not allowed to set ENx bit" (22.4.13); MODEx, THOLDx and
 * TREFRESHx are written with both clear (22.7.16, 22.7.19, 22.7.20), and
 * TSAMPLEx while no write of it is still crossing to the slow clock
 * (22.7.17); DMADOUBLEx changes with ENx and DMAENx clear (22.4.8). For the
 * sawtooth's registers the manual names no lock.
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

struct DacV7Regs {
    static constexpr Lock enabled1{"EN1", 0x00, 1u << 0};
    static constexpr Lock enabled2{"EN2", 0x00, 1u << 16};
    static constexpr Lock calibrating1{"CEN1", 0x00, 1u << 14};
    static constexpr Lock calibrating2{"CEN2", 0x00, 1u << 30};
    static constexpr Lock in_use1{"EN1 or CEN1", 0x00, (1u << 0) | (1u << 14)};
    static constexpr Lock in_use2{"EN2 or CEN2", 0x00, (1u << 16) | (1u << 30)};
    static constexpr Lock crossing1{"BWST1", 0x34, 1u << 15};
    static constexpr Lock crossing2{"BWST2", 0x34, 1u << 31};
    static constexpr Lock streaming1{"EN1 or DMAEN1", 0x00, (1u << 0) | (1u << 12)};
    static constexpr Lock streaming2{"EN2 or DMAEN2", 0x00, (1u << 16) | (1u << 28)};

    /// Control register (22.7.1): one half per channel.
    struct Cr {
        static constexpr Field en1{"EN1", 0, 1, calibrating1};
        static constexpr Field ten1{"TEN1", 1};
        static constexpr Field tsel1{"TSEL1", 2, 4, enabled1};
        static constexpr Field wave1{"WAVE1", 6, 2};
        static constexpr Field mamp1{"MAMP1", 8, 4, enabled1};
        static constexpr Field dmaen1{"DMAEN1", 12};
        static constexpr Field dmaudrie1{"DMAUDRIE1", 13};
        static constexpr Field cen1{"CEN1", 14, 1, enabled1};
        static constexpr Field en2{"EN2", 16, 1, calibrating2};
        static constexpr Field ten2{"TEN2", 17};
        static constexpr Field tsel2{"TSEL2", 18, 4, enabled2};
        static constexpr Field wave2{"WAVE2", 22, 2};
        static constexpr Field mamp2{"MAMP2", 24, 4, enabled2};
        static constexpr Field dmaen2{"DMAEN2", 28};
        static constexpr Field dmaudrie2{"DMAUDRIE2", 29};
        static constexpr Field cen2{"CEN2", 30, 1, enabled2};
        static constexpr Field fields[]{en1, ten1, tsel1, wave1, mamp1, dmaen1, dmaudrie1, cen1, en2, ten2, tsel2,
                                        wave2, mamp2, dmaen2, dmaudrie2, cen2};
        static constexpr Register reg{"CR", 0x00, 0x0000, fields};

        /// WAVE's codes.
        static constexpr uint32_t no_wave = 0, noise = 1, triangle = 2, sawtooth = 3;
    };

    /// Software trigger register (22.7.2, DAC_SWTRGR there). The block clears a
    /// bit once the output register is loaded.
    struct Swtrigr {
        static constexpr Field swtrig1{"SWTRIG1", 0, 1, Access::w};
        static constexpr Field swtrig2{"SWTRIG2", 1, 1, Access::w};
        static constexpr Field swtrigb1{"SWTRIGB1", 16, 1, Access::w};   ///< the sawtooth's step
        static constexpr Field swtrigb2{"SWTRIGB2", 17, 1, Access::w};
        static constexpr Field fields[]{swtrig1, swtrig2, swtrigb1, swtrigb2};
        static constexpr Register reg{"SWTRIGR", 0x04, 0x0000, fields};
    };

    /// Channel 1's holding register (22.7.3): twelve bits, right-aligned.
    struct Dhr12r1 {
        static constexpr Field data{"DACC1DHR", 0, 12};
        static constexpr Field second{"DACC1DHRB", 16, 12};   ///< the pair's second sample
        static constexpr Field fields[]{data, second};
        static constexpr Register reg{"DHR12R1", 0x08, 0x0000, fields};
    };

    /// Channel 1's holding register (22.7.4): twelve bits, left-aligned.
    struct Dhr12l1 {
        static constexpr Field data{"DACC1DHR", 4, 12};
        static constexpr Field second{"DACC1DHRB", 20, 12};   ///< the pair's second sample
        static constexpr Field fields[]{data, second};
        static constexpr Register reg{"DHR12L1", 0x0C, 0x0000, fields};
    };

    /// Channel 1's holding register (22.7.5): eight bits, the upper eight of the twelve.
    struct Dhr8r1 {
        static constexpr Field data{"DACC1DHR", 0, 8};
        static constexpr Field second{"DACC1DHRB", 8, 8};   ///< the pair's second sample
        static constexpr Field fields[]{data, second};
        static constexpr Register reg{"DHR8R1", 0x10, 0x0000, fields};
    };

    /// Channel 2's holding register (22.7.6): twelve bits, right-aligned.
    struct Dhr12r2 {
        static constexpr Field data{"DACC2DHR", 0, 12};
        static constexpr Field second{"DACC2DHRB", 16, 12};   ///< the pair's second sample
        static constexpr Field fields[]{data, second};
        static constexpr Register reg{"DHR12R2", 0x14, 0x0000, fields};
    };

    /// Channel 2's holding register (22.7.7): twelve bits, left-aligned.
    struct Dhr12l2 {
        static constexpr Field data{"DACC2DHR", 4, 12};
        static constexpr Field second{"DACC2DHRB", 20, 12};   ///< the pair's second sample
        static constexpr Field fields[]{data, second};
        static constexpr Register reg{"DHR12L2", 0x18, 0x0000, fields};
    };

    /// Channel 2's holding register (22.7.8): eight bits, the upper eight of the twelve.
    struct Dhr8r2 {
        static constexpr Field data{"DACC2DHR", 0, 8};
        static constexpr Field second{"DACC2DHRB", 8, 8};   ///< the pair's second sample
        static constexpr Field fields[]{data, second};
        static constexpr Register reg{"DHR8R2", 0x1C, 0x0000, fields};
    };

    /// Both channels in one word (22.7.9), right-aligned.
    struct Dhr12rd {
        static constexpr Field data1{"DACC1DHR", 0, 12};
        static constexpr Field data2{"DACC2DHR", 16, 12};
        static constexpr Field fields[]{data1, data2};
        static constexpr Register reg{"DHR12RD", 0x20, 0x0000, fields};
    };

    /// Both channels in one word (22.7.10), left-aligned.
    struct Dhr12ld {
        static constexpr Field data1{"DACC1DHR", 4, 12};
        static constexpr Field data2{"DACC2DHR", 20, 12};
        static constexpr Field fields[]{data1, data2};
        static constexpr Register reg{"DHR12LD", 0x24, 0x0000, fields};
    };

    /// Both channels in one word (22.7.11), eight bits each.
    struct Dhr8rd {
        static constexpr Field data1{"DACC1DHR", 0, 8};
        static constexpr Field data2{"DACC2DHR", 8, 8};
        static constexpr Field fields[]{data1, data2};
        static constexpr Register reg{"DHR8RD", 0x28, 0x0000, fields};
    };

    /// Channel 1's output register (22.7.12): what the converter converts.
    struct Dor1 {
        static constexpr Field data{"DACC1DOR", 0, 12, Access::r};
        static constexpr Field second{"DACC1DORB", 16, 12, Access::r};
        static constexpr Field fields[]{data, second};
        static constexpr Register reg{"DOR1", 0x2C, 0x0000, fields};
    };

    /// Channel 2's output register (22.7.13): what the converter converts.
    struct Dor2 {
        static constexpr Field data{"DACC2DOR", 0, 12, Access::r};
        static constexpr Field second{"DACC2DORB", 16, 12, Access::r};
        static constexpr Field fields[]{data, second};
        static constexpr Register reg{"DOR2", 0x30, 0x0000, fields};
    };

    /// Status register (22.7.14).
    struct Sr {
        static constexpr Field dac1rdy{"DAC1RDY", 11, 1, Access::r};
        static constexpr Field dorstat1{"DORSTAT1", 12, 1, Access::r};   ///< 1: DORB is what is converted
        static constexpr Field dmaudr1{"DMAUDR1", 13, 1, Access::rc_w1};
        static constexpr Field cal_flag1{"CAL_FLAG1", 14, 1, Access::r};
        static constexpr Field bwst1{"BWST1", 15, 1, Access::r};
        static constexpr Field dac2rdy{"DAC2RDY", 27, 1, Access::r};
        static constexpr Field dorstat2{"DORSTAT2", 28, 1, Access::r};   ///< 1: DORB is what is converted
        static constexpr Field dmaudr2{"DMAUDR2", 29, 1, Access::rc_w1};
        static constexpr Field cal_flag2{"CAL_FLAG2", 30, 1, Access::r};
        static constexpr Field bwst2{"BWST2", 31, 1, Access::r};
        static constexpr Field fields[]{dac1rdy, dorstat1, dmaudr1, cal_flag1, bwst1, dac2rdy, dorstat2, dmaudr2,
                                        cal_flag2, bwst2};
        static constexpr Register reg{"SR", 0x34, 0x0000, fields};
    };

    /// Calibration control register (22.7.15). A reset loads the factory's trim,
    /// a value of each chip's own, where zero stands here.
    struct Ccr {
        static constexpr Field otrim1{"OTRIM1", 0, 5};
        static constexpr Field otrim2{"OTRIM2", 16, 5};
        static constexpr Field fields[]{otrim1, otrim2};
        static constexpr Register reg{"CCR", 0x38, 0x0000, fields};
    };

    /// Mode control register (22.7.16).
    struct Mcr {
        static constexpr Field mode1{"MODE1", 0, 3, in_use1};
        static constexpr Field dmadouble1{"DMADOUBLE1", 8, 1, streaming1};
        static constexpr Field sinformat1{"SINFORMAT1", 9};
        static constexpr Field hfsel{"HFSEL", 14, 2};
        static constexpr Field mode2{"MODE2", 16, 3, in_use2};
        static constexpr Field dmadouble2{"DMADOUBLE2", 24, 1, streaming2};
        static constexpr Field sinformat2{"SINFORMAT2", 25};
        static constexpr Field fields[]{mode1, dmadouble1, sinformat1, hfsel, mode2, dmadouble2, sinformat2};
        static constexpr Register reg{"MCR", 0x3C, 0x0000, fields};

        /// MODE's bits: bit 1 set is the buffer off, bit 2 set sample-and-hold.
        static constexpr uint32_t unbuffered = 2, sample_hold = 4;
    };

    /// Channel 1's sample time (22.7.17): TSAMPLE + 1 periods of the slow clock.
    struct Shsr1 {
        static constexpr Field tsample{"TSAMPLE1", 0, 10, crossing1};
        static constexpr Field fields[]{tsample};
        static constexpr Register reg{"SHSR1", 0x40, 0x0000, fields};
    };

    /// Channel 2's sample time (22.7.18): TSAMPLE + 1 periods of the slow clock.
    struct Shsr2 {
        static constexpr Field tsample{"TSAMPLE2", 0, 10, crossing2};
        static constexpr Field fields[]{tsample};
        static constexpr Register reg{"SHSR2", 0x44, 0x0000, fields};
    };

    /// The hold times (22.7.19), in periods of the slow clock.
    struct Shhr {
        static constexpr Field thold1{"THOLD1", 0, 10, in_use1};
        static constexpr Field thold2{"THOLD2", 16, 10, in_use2};
        static constexpr Field fields[]{thold1, thold2};
        static constexpr Register reg{"SHHR", 0x48, 0x0001'0001, fields};
    };

    /// The refresh times (22.7.20), in periods of the slow clock.
    struct Shrr {
        static constexpr Field trefresh1{"TREFRESH1", 0, 8, in_use1};
        static constexpr Field trefresh2{"TREFRESH2", 16, 8, in_use2};
        static constexpr Field fields[]{trefresh1, trefresh2};
        static constexpr Register reg{"SHRR", 0x4C, 0x0001'0001, fields};
    };

    /// Channel 1's sawtooth (22.7.21): where it starts again, twelve bits, and
    /// its step in 12.4 format; STDIR set counts up.
    struct Str1 {
        static constexpr Field strstdata{"STRSTDATA1", 0, 12};
        static constexpr Field stdir{"STDIR1", 12};
        static constexpr Field stincdata{"STINCDATA1", 16, 16};
        static constexpr Field fields[]{strstdata, stdir, stincdata};
        static constexpr Register reg{"STR1", 0x58, 0x0000, fields};
    };

    /// Channel 2's sawtooth (22.7.22): where it starts again, twelve bits, and
    /// its step in 12.4 format; STDIR set counts up.
    /// The manual's text here has one bit more, STEXT2 at 13, choosing a reset
    /// value it defines nowhere; its own register map (table 196) and the
    /// device headers have the bit reserved, and so has this.
    struct Str2 {
        static constexpr Field strstdata{"STRSTDATA2", 0, 12};
        static constexpr Field stdir{"STDIR2", 12};
        static constexpr Field stincdata{"STINCDATA2", 16, 16};
        static constexpr Field fields[]{strstdata, stdir, stincdata};
        static constexpr Register reg{"STR2", 0x5C, 0x0000, fields};
    };

    /// The sawtooth's two triggers (22.7.23), by channel.
    struct Stmodr {
        static constexpr Field strsttrigsel1{"STRSTTRIGSEL1", 0, 4};
        static constexpr Field stinctrigsel1{"STINCTRIGSEL1", 8, 4};
        static constexpr Field strsttrigsel2{"STRSTTRIGSEL2", 16, 4};
        static constexpr Field stinctrigsel2{"STINCTRIGSEL2", 24, 4};
        static constexpr Field fields[]{strsttrigsel1, stinctrigsel1, strsttrigsel2, stinctrigsel2};
        static constexpr Register reg{"STMODR", 0x60, 0x0000, fields};
    };

    static constexpr Register registers[]{Cr::reg, Swtrigr::reg, Dhr12r1::reg, Dhr12l1::reg, Dhr8r1::reg,
                                          Dhr12r2::reg, Dhr12l2::reg, Dhr8r2::reg, Dhr12rd::reg, Dhr12ld::reg,
                                          Dhr8rd::reg, Dor1::reg, Dor2::reg, Sr::reg, Ccr::reg, Mcr::reg, Shsr1::reg,
                                          Shsr2::reg, Shhr::reg, Shrr::reg, Str1::reg, Str2::reg, Stmodr::reg};
    static constexpr RegisterBlock block{"dac_v7", 0x64, registers};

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
        Word CCR;
        Word MCR;
        Word SHSR1;
        Word SHSR2;
        Word SHHR;
        Word SHRR;
        Word RESERVED[2];
        Word STR1;
        Word STR2;
        Word STMODR;
    };
};

static_assert(well_formed(DacV7Regs::block));
static_assert(DacV7Regs::enabled1.mask == DacV7Regs::Cr::en1 &&
              DacV7Regs::enabled2.mask == DacV7Regs::Cr::en2 &&
              DacV7Regs::calibrating1.mask == DacV7Regs::Cr::cen1 &&
              DacV7Regs::calibrating2.mask == DacV7Regs::Cr::cen2 &&
              DacV7Regs::in_use1.mask == (DacV7Regs::Cr::en1 | DacV7Regs::Cr::cen1) &&
              DacV7Regs::in_use2.mask == (DacV7Regs::Cr::en2 | DacV7Regs::Cr::cen2) &&
              DacV7Regs::crossing1.offset == DacV7Regs::Sr::reg.offset &&
                  DacV7Regs::crossing1.mask == DacV7Regs::Sr::bwst1 &&
              DacV7Regs::crossing2.offset == DacV7Regs::Sr::reg.offset &&
                  DacV7Regs::crossing2.mask == DacV7Regs::Sr::bwst2 &&
              DacV7Regs::streaming1.mask == (DacV7Regs::Cr::en1 | DacV7Regs::Cr::dmaen1) &&
              DacV7Regs::streaming2.mask == (DacV7Regs::Cr::en2 | DacV7Regs::Cr::dmaen2));
static_assert(DacV7Regs::Cr::en2 == DacV7Regs::Cr::en1 << 16 &&
              DacV7Regs::Cr::ten2 == DacV7Regs::Cr::ten1 << 16 &&
              DacV7Regs::Cr::tsel2 == DacV7Regs::Cr::tsel1 << 16 &&
              DacV7Regs::Cr::wave2 == DacV7Regs::Cr::wave1 << 16 &&
              DacV7Regs::Cr::mamp2 == DacV7Regs::Cr::mamp1 << 16 &&
              DacV7Regs::Cr::dmaen2 == DacV7Regs::Cr::dmaen1 << 16 &&
              DacV7Regs::Cr::dmaudrie2 == DacV7Regs::Cr::dmaudrie1 << 16 &&
              DacV7Regs::Cr::cen2 == DacV7Regs::Cr::cen1 << 16 &&
              DacV7Regs::Sr::dmaudr2 == DacV7Regs::Sr::dmaudr1 << 16 &&
              DacV7Regs::Sr::cal_flag2 == DacV7Regs::Sr::cal_flag1 << 16 &&
              DacV7Regs::Sr::bwst2 == DacV7Regs::Sr::bwst1 << 16 &&
              DacV7Regs::Sr::dorstat2 == DacV7Regs::Sr::dorstat1 << 16 &&
              DacV7Regs::Mcr::mode2 == DacV7Regs::Mcr::mode1 << 16 &&
              DacV7Regs::Mcr::dmadouble2 == DacV7Regs::Mcr::dmadouble1 << 16 &&
              DacV7Regs::Mcr::sinformat2 == DacV7Regs::Mcr::sinformat1 << 16 &&
              DacV7Regs::Ccr::otrim2 == DacV7Regs::Ccr::otrim1 << 16 &&
              DacV7Regs::Shhr::thold2 == DacV7Regs::Shhr::thold1 << 16 &&
              DacV7Regs::Shrr::trefresh2 == DacV7Regs::Shrr::trefresh1 << 16 &&
              DacV7Regs::Stmodr::strsttrigsel2 == DacV7Regs::Stmodr::strsttrigsel1 << 16 &&
              DacV7Regs::Stmodr::stinctrigsel2 == DacV7Regs::Stmodr::stinctrigsel1 << 16 &&
              DacV7Regs::Sr::dac2rdy == DacV7Regs::Sr::dac1rdy << 16,
              "channel 2's fields are channel 1's, sixteen bits up");
static_assert(offsetof(DacV7Regs::Block<MmioWord>, SWTRIGR) == DacV7Regs::Swtrigr::reg.offset &&
                  offsetof(DacV7Regs::Block<MmioWord>, DHR12R1) == DacV7Regs::Dhr12r1::reg.offset &&
                  offsetof(DacV7Regs::Block<MmioWord>, DHR12L1) == DacV7Regs::Dhr12l1::reg.offset &&
                  offsetof(DacV7Regs::Block<MmioWord>, DHR8R1) == DacV7Regs::Dhr8r1::reg.offset &&
                  offsetof(DacV7Regs::Block<MmioWord>, DHR12R2) == DacV7Regs::Dhr12r2::reg.offset &&
                  offsetof(DacV7Regs::Block<MmioWord>, DHR12L2) == DacV7Regs::Dhr12l2::reg.offset &&
                  offsetof(DacV7Regs::Block<MmioWord>, DHR8R2) == DacV7Regs::Dhr8r2::reg.offset &&
                  offsetof(DacV7Regs::Block<MmioWord>, DHR12RD) == DacV7Regs::Dhr12rd::reg.offset &&
                  offsetof(DacV7Regs::Block<MmioWord>, DHR12LD) == DacV7Regs::Dhr12ld::reg.offset &&
                  offsetof(DacV7Regs::Block<MmioWord>, DHR8RD) == DacV7Regs::Dhr8rd::reg.offset &&
                  offsetof(DacV7Regs::Block<MmioWord>, DOR1) == DacV7Regs::Dor1::reg.offset &&
                  offsetof(DacV7Regs::Block<MmioWord>, DOR2) == DacV7Regs::Dor2::reg.offset &&
                  offsetof(DacV7Regs::Block<MmioWord>, SR) == DacV7Regs::Sr::reg.offset &&
                  offsetof(DacV7Regs::Block<MmioWord>, CCR) == DacV7Regs::Ccr::reg.offset &&
                  offsetof(DacV7Regs::Block<MmioWord>, MCR) == DacV7Regs::Mcr::reg.offset &&
                  offsetof(DacV7Regs::Block<MmioWord>, SHSR1) == DacV7Regs::Shsr1::reg.offset &&
                  offsetof(DacV7Regs::Block<MmioWord>, SHSR2) == DacV7Regs::Shsr2::reg.offset &&
                  offsetof(DacV7Regs::Block<MmioWord>, SHHR) == DacV7Regs::Shhr::reg.offset &&
                  offsetof(DacV7Regs::Block<MmioWord>, SHRR) == DacV7Regs::Shrr::reg.offset &&
                  offsetof(DacV7Regs::Block<MmioWord>, STR1) == DacV7Regs::Str1::reg.offset &&
                  offsetof(DacV7Regs::Block<MmioWord>, STR2) == DacV7Regs::Str2::reg.offset &&
                  offsetof(DacV7Regs::Block<MmioWord>, STMODR) == DacV7Regs::Stmodr::reg.offset &&
                  sizeof(DacV7Regs::Block<MmioWord>) == DacV7Regs::block.size,
              "the map and the description put a register at one offset");

} // namespace brio
