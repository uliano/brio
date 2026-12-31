/*
 * ltdc_v1.hpp
 *
 * The registers of ST's LCD-TFT display controller (LTDC), version 1: a
 * timing generator and two layers that read their pixels out of memory. The
 * STM32F4 parts with a display interface carry it. This file is the
 * description the driver (brio/st/ltdc_v1.hpp), the host's model
 * (brio/host/sim_ltdc_v1.hpp) and the suite are written against, in the
 * words of util/register.hpp.
 *
 * The source is the manual: RM0090 Rev 22 section 16.7. The device headers
 * and the SVD files were compared with it field by field
 * (test/st_registers).
 *
 * The two layers are one set of twelve registers twice, 0x80 bytes apart,
 * named LxCR and so on as the manual names them.
 *
 * Every layer register but LxCLUTWR is shadowed (16.4.1): a write waits for
 * a reload, and a read gives what is in force. The description says it with
 * `shadowed()`; no field is locked by another bit.
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include "util/register.hpp"

namespace brio {

struct LtdcV1Regs {
    static constexpr uint8_t layers = 2;
    static constexpr uint16_t layer_stride = 0x80;

    // ---- the timing generator ---------------------------------------------------

    /// Synchronization size (16.7.1): each width less one.
    struct Sscr {
        static constexpr Field vsh{"VSH", 0, 11};
        static constexpr Field hsw{"HSW", 16, 12};
        static constexpr Field fields[]{vsh, hsw};
        static constexpr Register reg{"SSCR", 0x08, 0x0000'0000, fields};
    };
    /// Back porch (16.7.2), accumulated with the synchronization, less one.
    struct Bpcr {
        static constexpr Field avbp{"AVBP", 0, 11};
        static constexpr Field ahbp{"AHBP", 16, 12};
        static constexpr Field fields[]{avbp, ahbp};
        static constexpr Register reg{"BPCR", 0x0C, 0x0000'0000, fields};
    };
    /// Active area (16.7.3), accumulated with the two before it, less one.
    struct Awcr {
        static constexpr Field aah{"AAH", 0, 11};
        static constexpr Field aaw{"AAW", 16, 12};
        static constexpr Field fields[]{aah, aaw};
        static constexpr Register reg{"AWCR", 0x10, 0x0000'0000, fields};
    };
    /// The whole line and the whole frame (16.7.4), less one.
    struct Twcr {
        static constexpr Field totalh{"TOTALH", 0, 11};
        static constexpr Field totalw{"TOTALW", 16, 12};
        static constexpr Field fields[]{totalh, totalw};
        static constexpr Register reg{"TWCR", 0x14, 0x0000'0000, fields};
    };

    /// Global control (16.7.5).
    struct Gcr {
        static constexpr Field ltdcen{"LTDCEN", 0};
        static constexpr Field dbw{"DBW", 4, 3, Access::r};
        static constexpr Field dgw{"DGW", 8, 3, Access::r};
        static constexpr Field drw{"DRW", 12, 3, Access::r};
        static constexpr Field den{"DEN", 16};
        static constexpr Field pcpol{"PCPOL", 28};
        static constexpr Field depol{"DEPOL", 29};
        static constexpr Field vspol{"VSPOL", 30};
        static constexpr Field hspol{"HSPOL", 31};
        static constexpr Field fields[]{ltdcen, dbw, dgw, drw, den, pcpol, depol, vspol, hspol};
        static constexpr Register reg{"GCR", 0x18, 0x0000'2220, fields};
    };

    /// Shadow reload (16.7.6): both bits set by software and cleared by the
    /// hardware when the reload is done.
    struct Srcr {
        static constexpr Field imr{"IMR", 0, 1, Access::rs};
        static constexpr Field vbr{"VBR", 1, 1, Access::rs};
        static constexpr Field fields[]{imr, vbr};
        static constexpr Register reg{"SRCR", 0x24, 0x0000'0000, fields};
    };

    /// Background colour (16.7.7).
    struct Bccr {
        static constexpr Field blue{"BCBLUE", 0, 8};
        static constexpr Field green{"BCGREEN", 8, 8};
        static constexpr Field red{"BCRED", 16, 8};
        static constexpr Field fields[]{blue, green, red};
        static constexpr Register reg{"BCCR", 0x2C, 0x0000'0000, fields};
    };

    // ---- the events: one position in three registers -----------------------------

    /// Interrupt enables (16.7.8).
    struct Ier {
        static constexpr Field lie{"LIE", 0};
        static constexpr Field fuie{"FUIE", 1};
        static constexpr Field terrie{"TERRIE", 2};
        static constexpr Field rrie{"RRIE", 3};
        static constexpr Field fields[]{lie, fuie, terrie, rrie};
        static constexpr Register reg{"IER", 0x34, 0x0000'0000, fields};
    };
    /// Interrupt status (16.7.9).
    struct Isr {
        static constexpr Field lif{"LIF", 0, 1, Access::r};
        static constexpr Field fuif{"FUIF", 1, 1, Access::r};
        static constexpr Field terrif{"TERRIF", 2, 1, Access::r};
        static constexpr Field rrif{"RRIF", 3, 1, Access::r};
        static constexpr Field fields[]{lif, fuif, terrif, rrif};
        static constexpr Register reg{"ISR", 0x38, 0x0000'0000, fields};
        static constexpr uint32_t all = 0x0F;
    };
    /// Interrupt clear (16.7.10): a 1 clears the flag at the same position.
    struct Icr {
        static constexpr Field clif{"CLIF", 0, 1, Access::w};
        static constexpr Field cfuif{"CFUIF", 1, 1, Access::w};
        static constexpr Field cterrif{"CTERRIF", 2, 1, Access::w};
        static constexpr Field crrif{"CRRIF", 3, 1, Access::w};
        static constexpr Field fields[]{clif, cfuif, cterrif, crrif};
        static constexpr Register reg{"ICR", 0x3C, 0x0000'0000, fields};
    };
    /// The line of the line event (16.7.11).
    struct Lipcr {
        static constexpr Field lipos{"LIPOS", 0, 11};
        static constexpr Field fields[]{lipos};
        static constexpr Register reg{"LIPCR", 0x40, 0x0000'0000, fields};
    };

    // ---- what the generator is doing ----------------------------------------------

    /// Current position (16.7.12).
    struct Cpsr {
        static constexpr Field cypos{"CYPOS", 0, 16, Access::r};
        static constexpr Field cxpos{"CXPOS", 16, 16, Access::r};
        static constexpr Field fields[]{cypos, cxpos};
        static constexpr Register reg{"CPSR", 0x44, 0x0000'0000, fields};
    };
    /// Current phase (16.7.13), 1 for a signal in its active state whatever
    /// its polarity.
    struct Cdsr {
        static constexpr Field vdes{"VDES", 0, 1, Access::r};
        static constexpr Field hdes{"HDES", 1, 1, Access::r};
        static constexpr Field vsyncs{"VSYNCS", 2, 1, Access::r};
        static constexpr Field hsyncs{"HSYNCS", 3, 1, Access::r};
        static constexpr Field fields[]{vdes, hdes, vsyncs, hsyncs};
        static constexpr Register reg{"CDSR", 0x48, 0x0000'000F, fields};
    };

    // ---- a layer --------------------------------------------------------------------

    static constexpr Repeat twice{.count = layers, .stride = layer_stride, .first = 1};

    /// Layer control (16.7.14).
    struct LxCr {
        static constexpr Field len{"LEN", 0};
        static constexpr Field colken{"COLKEN", 1};
        static constexpr Field cluten{"CLUTEN", 4};
        static constexpr Field fields[]{len, colken, cluten};
        static constexpr Register reg{"LxCR", 0x84, 0x0000'0000, fields, twice};
    };
    /// The window's first and last pixel (16.7.15), counted as the generator
    /// counts.
    struct LxWhpcr {
        static constexpr Field start{"WHSTPOS", 0, 12};
        static constexpr Field stop{"WHSPPOS", 16, 12};
        static constexpr Field fields[]{start, stop};
        static constexpr Register reg{"LxWHPCR", 0x88, 0x0000'0000, fields, twice};
    };
    /// Its first and last line (16.7.16).
    struct LxWvpcr {
        static constexpr Field start{"WVSTPOS", 0, 11};
        static constexpr Field stop{"WVSPPOS", 16, 11};
        static constexpr Field fields[]{start, stop};
        static constexpr Register reg{"LxWVPCR", 0x8C, 0x0000'0000, fields, twice};
    };
    /// Colour key (16.7.17).
    struct LxCkcr {
        static constexpr Field blue{"CKBLUE", 0, 8};
        static constexpr Field green{"CKGREEN", 8, 8};
        static constexpr Field red{"CKRED", 16, 8};
        static constexpr Field fields[]{blue, green, red};
        static constexpr Register reg{"LxCKCR", 0x90, 0x0000'0000, fields, twice};
    };
    /// Pixel format (16.7.18).
    struct LxPfcr {
        static constexpr Field pf{"PF", 0, 3};
        static constexpr Field fields[]{pf};
        static constexpr Register reg{"LxPFCR", 0x94, 0x0000'0000, fields, twice};
    };
    /// Constant alpha (16.7.19).
    struct LxCacr {
        static constexpr Field consta{"CONSTA", 0, 8};
        static constexpr Field fields[]{consta};
        static constexpr Register reg{"LxCACR", 0x98, 0x0000'00FF, fields, twice};
    };
    /// Default colour (16.7.20).
    struct LxDccr {
        static constexpr Field blue{"DCBLUE", 0, 8};
        static constexpr Field green{"DCGREEN", 8, 8};
        static constexpr Field red{"DCRED", 16, 8};
        static constexpr Field alpha{"DCALPHA", 24, 8};
        static constexpr Field fields[]{blue, green, red, alpha};
        static constexpr Register reg{"LxDCCR", 0x9C, 0x0000'0000, fields, twice};
    };
    /// Blending factors (16.7.21).
    struct LxBfcr {
        static constexpr Field bf2{"BF2", 0, 3};
        static constexpr Field bf1{"BF1", 8, 3};
        static constexpr Field fields[]{bf2, bf1};
        static constexpr Register reg{"LxBFCR", 0xA0, 0x0000'0607, fields, twice};
    };
    /// Where the pixels are (16.7.22).
    struct LxCfbar {
        static constexpr Field cfbadd{"CFBADD", 0, 32};
        static constexpr Field fields[]{cfbadd};
        static constexpr Register reg{"LxCFBAR", 0xAC, 0x0000'0000, fields, twice};
    };
    /// A line's length plus three, and the pitch, in bytes (16.7.23).
    struct LxCfblr {
        static constexpr Field cfbll{"CFBLL", 0, 13};
        static constexpr Field cfbp{"CFBP", 16, 13};
        static constexpr Field fields[]{cfbll, cfbp};
        static constexpr Register reg{"LxCFBLR", 0xB0, 0x0000'0000, fields, twice};
    };
    /// How many lines are fetched (16.7.24).
    struct LxCfblnr {
        static constexpr Field cfblnbr{"CFBLNBR", 0, 11};
        static constexpr Field fields[]{cfblnbr};
        static constexpr Register reg{"LxCFBLNR", 0xB4, 0x0000'0000, fields, twice};
    };
    /// An entry of the colour table (16.7.25), the one layer register that
    /// takes effect as it is written.
    struct LxClutwr {
        static constexpr Field blue{"BLUE", 0, 8, Access::w};
        static constexpr Field green{"GREEN", 8, 8, Access::w};
        static constexpr Field red{"RED", 16, 8, Access::w};
        static constexpr Field clutadd{"CLUTADD", 24, 8, Access::w};
        static constexpr Field fields[]{blue, green, red, clutadd};
        static constexpr Register reg{"LxCLUTWR", 0xC4, 0x0000'0000, fields, twice};
    };

    static constexpr Register registers[]{
        Sscr::reg,   Bpcr::reg,    Awcr::reg,    Twcr::reg,   Gcr::reg,    Srcr::reg,   Bccr::reg,
        Ier::reg,    Isr::reg,     Icr::reg,     Lipcr::reg,  Cpsr::reg,   Cdsr::reg,   LxCr::reg,
        LxWhpcr::reg, LxWvpcr::reg, LxCkcr::reg, LxPfcr::reg, LxCacr::reg, LxDccr::reg, LxBfcr::reg,
        LxCfbar::reg, LxCfblr::reg, LxCfblnr::reg, LxClutwr::reg};
    static constexpr RegisterBlock block{"ltdc_v1", 0x184, registers};

    /// Whether the register at `offset` waits for a reload (16.4.1: "all the
    /// Layer 1 and Layer 2 registers except the LTDC_LxCLUTWR register").
    static constexpr bool shadowed(uint32_t offset) {
        return offset >= LxCr::reg.offset && (offset - LxCr::reg.offset) % layer_stride !=
                                                 static_cast<uint32_t>(LxClutwr::reg.offset - LxCr::reg.offset);
    }

    /// A layer's map, `layer_stride` bytes of it.
    template <typename Word>
    struct Layer {
        Word CR;
        Word WHPCR;
        Word WVPCR;
        Word CKCR;
        Word PFCR;
        Word CACR;
        Word DCCR;
        Word BFCR;
        Word reserved0[2];
        Word CFBAR;
        Word CFBLR;
        Word CFBLNR;
        Word reserved1[3];
        Word CLUTWR;
        Word reserved2[15];
    };
    /// The block's map: `Word` is a memory-mapped register on a chip and a
    /// model's word on the host.
    template <typename Word>
    struct Block {
        Word reserved0[2];
        Word SSCR;
        Word BPCR;
        Word AWCR;
        Word TWCR;
        Word GCR;
        Word reserved1[2];
        Word SRCR;
        Word reserved2;
        Word BCCR;
        Word reserved3;
        Word IER;
        Word ISR;
        Word ICR;
        Word LIPCR;
        Word CPSR;
        Word CDSR;
        Word reserved4[14];
        Layer<Word> layer[layers];
    };
};

static_assert(well_formed(LtdcV1Regs::block));
static_assert(offsetof(LtdcV1Regs::Block<MmioWord>, GCR) == LtdcV1Regs::Gcr::reg.offset &&
                  offsetof(LtdcV1Regs::Block<MmioWord>, SRCR) == LtdcV1Regs::Srcr::reg.offset &&
                  offsetof(LtdcV1Regs::Block<MmioWord>, BCCR) == LtdcV1Regs::Bccr::reg.offset &&
                  offsetof(LtdcV1Regs::Block<MmioWord>, CDSR) == LtdcV1Regs::Cdsr::reg.offset &&
                  offsetof(LtdcV1Regs::Block<MmioWord>, layer) == LtdcV1Regs::LxCr::reg.offset &&
                  offsetof(LtdcV1Regs::Layer<MmioWord>, CFBAR) == LtdcV1Regs::LxCfbar::reg.offset - 0x84u &&
                  offsetof(LtdcV1Regs::Layer<MmioWord>, CLUTWR) == LtdcV1Regs::LxClutwr::reg.offset - 0x84u &&
                  sizeof(LtdcV1Regs::Layer<MmioWord>) == LtdcV1Regs::layer_stride &&
                  sizeof(LtdcV1Regs::Block<MmioWord>) == LtdcV1Regs::block.size,
              "the map and the description put a register at one offset");

} // namespace brio
