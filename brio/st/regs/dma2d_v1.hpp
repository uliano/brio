/*
 * dma2d_v1.hpp
 *
 * The registers of ST's Chrom-Art accelerator (DMA2D), version 1: a bus
 * master that fills, copies, converts and blends rectangles of pixels. The
 * STM32F4 parts with a display class memory interface carry it. This file is
 * the description the driver (brio/st/dma2d_v1.hpp), the host's model
 * (brio/host/sim_dma2d_v1.hpp) and the suite are written against, in the
 * words of util/register.hpp.
 *
 * The source is the manual: RM0090 Rev 22 section 11.5. The device headers
 * and the SVD files were compared with it field by field
 * (test/st_registers).
 *
 * The foreground's five registers and the background's five are the same
 * five twice, at other offsets, so each pair shares one list of fields.
 *
 * "These bits can only be written when data transfers are disabled. Once the
 * transfer has started, they are read-only" is said of nearly every field,
 * and is each one's lock below: CR.START for a transfer's, the converter's
 * own START for its colour table's ("Once the CLUT transfer has started",
 * 11.5.8). A table may not load beside a transfer (11.3.11), so the model
 * holds every configuration field against both.
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include "util/register.hpp"

namespace brio {

struct Dma2dV1Regs {
    static constexpr Lock transferring{"CR.START", 0x00, 1u << 0};
    static constexpr Lock foreground_loading{"FGPFCCR.START", 0x1C, 1u << 5};
    static constexpr Lock background_loading{"BGPFCCR.START", 0x24, 1u << 5};

    /// Control register (11.5.1).
    struct Cr {
        static constexpr Field start{"START", 0, 1, Access::rs};
        static constexpr Field susp{"SUSP", 1};
        static constexpr Field abort{"ABORT", 2, 1, Access::rs};
        static constexpr Field teie{"TEIE", 8};
        static constexpr Field tcie{"TCIE", 9};
        static constexpr Field twie{"TWIE", 10};
        static constexpr Field caeie{"CAEIE", 11};
        static constexpr Field ctcie{"CTCIE", 12};
        static constexpr Field ceie{"CEIE", 13};
        static constexpr Field mode{"MODE", 16, 2, transferring};
        static constexpr Field fields[]{start, susp, abort, teie, tcie, twie, caeie, ctcie, ceie, mode};
        static constexpr Register reg{"CR", 0x00, 0x0000'0000, fields};
        /// The six enables stand in ISR's order, eight bits up.
        static constexpr uint8_t enables_pos = 8;
    };

    /// Interrupt status register (11.5.2).
    struct Isr {
        static constexpr Field teif{"TEIF", 0, 1, Access::r};
        static constexpr Field tcif{"TCIF", 1, 1, Access::r};
        static constexpr Field twif{"TWIF", 2, 1, Access::r};
        static constexpr Field caeif{"CAEIF", 3, 1, Access::r};
        static constexpr Field ctcif{"CTCIF", 4, 1, Access::r};
        static constexpr Field ceif{"CEIF", 5, 1, Access::r};
        static constexpr Field fields[]{teif, tcif, twif, caeif, ctcif, ceif};
        static constexpr Register reg{"ISR", 0x04, 0x0000'0000, fields};
        static constexpr uint32_t all = 0x3F;
    };

    /// Interrupt flag clear register (11.5.3): a 1 clears the flag at the
    /// same position of ISR.
    struct Ifcr {
        static constexpr Field cteif{"CTEIF", 0, 1, Access::rc_w1};
        static constexpr Field ctcif{"CTCIF", 1, 1, Access::rc_w1};
        static constexpr Field ctwif{"CTWIF", 2, 1, Access::rc_w1};
        static constexpr Field caecif{"CAECIF", 3, 1, Access::rc_w1};
        static constexpr Field cctcif{"CCTCIF", 4, 1, Access::rc_w1};
        static constexpr Field cceif{"CCEIF", 5, 1, Access::rc_w1};
        static constexpr Field fields[]{cteif, ctcif, ctwif, caecif, cctcif, cceif};
        static constexpr Register reg{"IFCR", 0x08, 0x0000'0000, fields};
    };

    /// A memory address register: the foreground's, the background's and the
    /// output's (11.5.4, 11.5.6, 11.5.16), aligned as the image's format asks.
    struct Mar {
        static constexpr Field ma{"MA", 0, 32, transferring};
        static constexpr Field fields[]{ma};
        static constexpr Register foreground{"FGMAR", 0x0C, 0x0000'0000, fields};
        static constexpr Register background{"BGMAR", 0x14, 0x0000'0000, fields};
        static constexpr Register output{"OMAR", 0x3C, 0x0000'0000, fields};
    };

    /// A line offset register (11.5.5, 11.5.7, 11.5.17), in pixels.
    struct Or {
        static constexpr Field lo{"LO", 0, 14, transferring};
        static constexpr Field fields[]{lo};
        static constexpr Register foreground{"FGOR", 0x10, 0x0000'0000, fields};
        static constexpr Register background{"BGOR", 0x18, 0x0000'0000, fields};
        static constexpr Register output{"OOR", 0x40, 0x0000'0000, fields};
    };

    /// A pixel format converter's control register (11.5.8, 11.5.10).
    struct Pfccr {
        static constexpr Field cm{"CM", 0, 4, transferring};
        static constexpr Field ccm{"CCM", 4, 1, foreground_loading};
        static constexpr Field start{"START", 5, 1, Access::rs};
        static constexpr Field cs{"CS", 8, 8, foreground_loading};
        static constexpr Field am{"AM", 16, 2, transferring};
        static constexpr Field alpha{"ALPHA", 24, 8, transferring};
        static constexpr Field fields[]{cm, ccm, start, cs, am, alpha};
        static constexpr Register foreground{"FGPFCCR", 0x1C, 0x0000'0000, fields};

        /// The background's, at the same positions, under its own START.
        static constexpr Field bg_ccm{"CCM", 4, 1, background_loading};
        static constexpr Field bg_cs{"CS", 8, 8, background_loading};
        static constexpr Field bg_fields[]{cm, bg_ccm, start, bg_cs, am, alpha};
        static constexpr Register background{"BGPFCCR", 0x24, 0x0000'0000, bg_fields};
    };

    /// The colour of an A4 or A8 image (11.5.9, 11.5.11).
    struct Colr {
        static constexpr Field blue{"BLUE", 0, 8, transferring};
        static constexpr Field green{"GREEN", 8, 8, transferring};
        static constexpr Field red{"RED", 16, 8, transferring};
        static constexpr Field fields[]{blue, green, red};
        static constexpr Register foreground{"FGCOLR", 0x20, 0x0000'0000, fields};
        static constexpr Register background{"BGCOLR", 0x28, 0x0000'0000, fields};
    };

    /// Where a colour table is loaded from (11.5.12, 11.5.13).
    struct Cmar {
        static constexpr Field ma{"MA", 0, 32, foreground_loading};
        static constexpr Field fields[]{ma};
        static constexpr Register foreground{"FGCMAR", 0x2C, 0x0000'0000, fields};
        static constexpr Field bg_ma{"MA", 0, 32, background_loading};
        static constexpr Field bg_fields[]{bg_ma};
        static constexpr Register background{"BGCMAR", 0x30, 0x0000'0000, bg_fields};
    };

    /// Output format (11.5.14).
    struct Opfccr {
        static constexpr Field cm{"CM", 0, 3, transferring};
        static constexpr Field fields[]{cm};
        static constexpr Register reg{"OPFCCR", 0x34, 0x0000'0000, fields};
    };

    /// The colour of a fill (11.5.15), one word whose layout is the output
    /// format's: ARGB8888's is described, and the 16-bit formats' lie in its
    /// two low bytes as table 59 orders them.
    struct Ocolr {
        static constexpr Field blue{"BLUE", 0, 8, transferring};
        static constexpr Field green{"GREEN", 8, 8, transferring};
        static constexpr Field red{"RED", 16, 8, transferring};
        static constexpr Field alpha{"ALPHA", 24, 8, transferring};
        static constexpr Field fields[]{blue, green, red, alpha};
        static constexpr Register reg{"OCOLR", 0x38, 0x0000'0000, fields};
    };

    /// The rectangle (11.5.18).
    struct Nlr {
        static constexpr Field nl{"NL", 0, 16, transferring};
        static constexpr Field pl{"PL", 16, 14, transferring};
        static constexpr Field fields[]{nl, pl};
        static constexpr Register reg{"NLR", 0x44, 0x0000'0000, fields};
    };

    /// The line whose end raises TWIF (11.5.19).
    struct Lwr {
        static constexpr Field lw{"LW", 0, 16, transferring};
        static constexpr Field fields[]{lw};
        static constexpr Register reg{"LWR", 0x48, 0x0000'0000, fields};
    };

    /// The dead time between two accesses (11.5.20), the one setting that
    /// may change under a transfer (11.3.15).
    struct Amtcr {
        static constexpr Field en{"EN", 0};
        static constexpr Field dt{"DT", 8, 8};
        static constexpr Field fields[]{en, dt};
        static constexpr Register reg{"AMTCR", 0x4C, 0x0000'0000, fields};
    };

    /// The first word of each colour table: 256 words of memory in the
    /// block's map (11.3.5), reached by 32-bit accesses only (11.2).
    struct Clut {
        static constexpr uint16_t words = 256;
        static constexpr Field blue{"BLUE", 0, 8};
        static constexpr Field green{"GREEN", 8, 8};
        static constexpr Field red{"RED", 16, 8};
        static constexpr Field alpha{"ALPHA", 24, 8};
        static constexpr Field fields[]{blue, green, red, alpha};
        static constexpr Register foreground{"FGCLUT", 0x400, 0x0000'0000, fields};
        static constexpr Register background{"BGCLUT", 0x800, 0x0000'0000, fields};
    };

    static constexpr Register registers[]{
        Cr::reg,          Isr::reg,          Ifcr::reg,         Mar::foreground,   Or::foreground,
        Mar::background,  Or::background,    Pfccr::foreground, Colr::foreground,  Pfccr::background,
        Colr::background, Cmar::foreground,  Cmar::background,  Opfccr::reg,       Ocolr::reg,
        Mar::output,      Or::output,        Nlr::reg,          Lwr::reg,          Amtcr::reg,
        Clut::foreground, Clut::background};
    static constexpr RegisterBlock block{"dma2d_v1", 0xC00, registers};

    /// The block's map: `Word` is a memory-mapped register on a chip and a
    /// model's word on the host.
    template <typename Word>
    struct Block {
        Word CR;
        Word ISR;
        Word IFCR;
        Word FGMAR;
        Word FGOR;
        Word BGMAR;
        Word BGOR;
        Word FGPFCCR;
        Word FGCOLR;
        Word BGPFCCR;
        Word BGCOLR;
        Word FGCMAR;
        Word BGCMAR;
        Word OPFCCR;
        Word OCOLR;
        Word OMAR;
        Word OOR;
        Word NLR;
        Word LWR;
        Word AMTCR;
        Word reserved[236];
        Word FGCLUT[Clut::words];
        Word BGCLUT[Clut::words];
    };
};

static_assert(well_formed(Dma2dV1Regs::block));
static_assert(Dma2dV1Regs::transferring.mask == Dma2dV1Regs::Cr::start &&
              Dma2dV1Regs::foreground_loading.offset == Dma2dV1Regs::Pfccr::foreground.offset &&
              Dma2dV1Regs::background_loading.offset == Dma2dV1Regs::Pfccr::background.offset &&
              Dma2dV1Regs::foreground_loading.mask == Dma2dV1Regs::Pfccr::start);
static_assert(Dma2dV1Regs::Cr::teie.mask == Dma2dV1Regs::Isr::teif.mask << Dma2dV1Regs::Cr::enables_pos &&
              Dma2dV1Regs::Cr::ceie.mask == Dma2dV1Regs::Isr::ceif.mask << Dma2dV1Regs::Cr::enables_pos);
static_assert(offsetof(Dma2dV1Regs::Block<MmioWord>, OPFCCR) == Dma2dV1Regs::Opfccr::reg.offset &&
                  offsetof(Dma2dV1Regs::Block<MmioWord>, AMTCR) == Dma2dV1Regs::Amtcr::reg.offset &&
                  offsetof(Dma2dV1Regs::Block<MmioWord>, FGCLUT) == Dma2dV1Regs::Clut::foreground.offset &&
                  offsetof(Dma2dV1Regs::Block<MmioWord>, BGCLUT) == Dma2dV1Regs::Clut::background.offset &&
                  sizeof(Dma2dV1Regs::Block<MmioWord>) == Dma2dV1Regs::block.size,
              "the map and the description put a register at one offset");

} // namespace brio
