/*
 * bdma_v1_extend.hpp
 *
 * The registers of the four channels the CH32V303 adds to its second DMA
 * controller past the seventh. The controller is the basic one of
 * st/regs/bdma_v1.hpp, whose words are used here; its two flag registers have
 * room for eight channels and its map for as many, and WCH gave channels 8 to
 * 11 a place of their own: they start at offset 0x90 of the controller, where
 * an eighth channel would straddle them, sixteen bytes apart with no reserved
 * word between two, and their flags are in a second pair of registers behind
 * them (CH32FV2x_V3xRM V2.3, tables 11-8 and sections 11.3.7 to 11.3.12).
 *
 * Offsets here are from the first of the four, `at` bytes into the
 * controller. A register keeps the name st/regs/bdma_v1.hpp gives it and
 * names the manual's in its comment; every field is that file's, but for the
 * flags, whose names carry the channel.
 */

#pragma once

#include <stddef.h>

#include "st/regs/bdma_v1.hpp"
#include "util/register.hpp"

namespace brio {

struct BdmaV1ExtendRegs {
    /// Where the block starts in its controller.
    static constexpr uint16_t at = 0x90;
    static constexpr uint8_t first = 8;
    static constexpr uint8_t channels = 4;
    static constexpr Repeat per_channel{channels, 0x10, first};

    /// A channel's own EN, as in st/regs/bdma_v1.hpp.
    static constexpr Lock enabled{"EN", 0x00, 1u << 0};

    /// DMA2_CFGRx, x = 8 to 11 (11.3.7).
    struct Ccr {
        static constexpr Field fields[]{{"EN", 0},
                                        {"TCIE", 1, 1, enabled},
                                        {"HTIE", 2, 1, enabled},
                                        {"TEIE", 3, 1, enabled},
                                        {"DIR", 4, 1, enabled},
                                        {"CIRC", 5, 1, enabled},
                                        {"PINC", 6, 1, enabled},
                                        {"MINC", 7, 1, enabled},
                                        {"PSIZE", 8, 2, enabled},
                                        {"MSIZE", 10, 2, enabled},
                                        {"PL", 12, 2, enabled},
                                        {"MEM2MEM", 14, 1, enabled}};
        static constexpr Register reg{"CCR", 0x00, 0x0000'0000, fields, per_channel};
    };
    /// DMA2_CNTRx, DMA2_PADDRx and DMA2_MADDRx (11.3.8 to 11.3.10).
    struct Cndtr {
        static constexpr Field fields[]{{"NDT", 0, 16, enabled}};
        static constexpr Register reg{"CNDTR", 0x04, 0x0000'0000, fields, per_channel};
    };
    struct Cpar {
        static constexpr Field fields[]{{"PA", 0, 32, enabled}};
        static constexpr Register reg{"CPAR", 0x08, 0x0000'0000, fields, per_channel};
    };
    struct Cmar {
        static constexpr Field fields[]{{"MA", 0, 32, enabled}};
        static constexpr Register reg{"CMAR", 0x0C, 0x0000'0000, fields, per_channel};
    };

    /// DMA2_EXTEM_INTFR (11.3.11): channel 8's group lowest.
    struct Isr {
        static constexpr Field fields[]{{"GIF8", 0, 1, Access::r},
                                        {"TCIF8", 1, 1, Access::r},
                                        {"HTIF8", 2, 1, Access::r},
                                        {"TEIF8", 3, 1, Access::r},
                                        {"GIF9", 4, 1, Access::r},
                                        {"TCIF9", 5, 1, Access::r},
                                        {"HTIF9", 6, 1, Access::r},
                                        {"TEIF9", 7, 1, Access::r},
                                        {"GIF10", 8, 1, Access::r},
                                        {"TCIF10", 9, 1, Access::r},
                                        {"HTIF10", 10, 1, Access::r},
                                        {"TEIF10", 11, 1, Access::r},
                                        {"GIF11", 12, 1, Access::r},
                                        {"TCIF11", 13, 1, Access::r},
                                        {"HTIF11", 14, 1, Access::r},
                                        {"TEIF11", 15, 1, Access::r}};
        static constexpr Register reg{"ISR", 0x40, 0x0000'0000, fields};
    };
    /// DMA2_EXTEM_INTFCR (11.3.12).
    struct Ifcr {
        static constexpr Field fields[]{{"CGIF8", 0, 1, Access::w},
                                        {"CTCIF8", 1, 1, Access::w},
                                        {"CHTIF8", 2, 1, Access::w},
                                        {"CTEIF8", 3, 1, Access::w},
                                        {"CGIF9", 4, 1, Access::w},
                                        {"CTCIF9", 5, 1, Access::w},
                                        {"CHTIF9", 6, 1, Access::w},
                                        {"CTEIF9", 7, 1, Access::w},
                                        {"CGIF10", 8, 1, Access::w},
                                        {"CTCIF10", 9, 1, Access::w},
                                        {"CHTIF10", 10, 1, Access::w},
                                        {"CTEIF10", 11, 1, Access::w},
                                        {"CGIF11", 12, 1, Access::w},
                                        {"CTCIF11", 13, 1, Access::w},
                                        {"CHTIF11", 14, 1, Access::w},
                                        {"CTEIF11", 15, 1, Access::w}};
        static constexpr Register reg{"IFCR", 0x44, 0x0000'0000, fields};
    };

    static constexpr Register registers[]{Ccr::reg, Cndtr::reg, Cpar::reg, Cmar::reg, Isr::reg, Ifcr::reg};
    static constexpr RegisterBlock block{"bdma_v1_extend", 0x48, registers};

    template <typename Word>
    struct Channel {
        Word CCR;
        Word CNDTR;
        Word CPAR;
        Word CMAR;
    };
    template <typename Word>
    struct Block {
        Channel<Word> channel[channels];   ///< channel x at [x - first]
        Word ISR;
        Word IFCR;
    };
};

static_assert(well_formed(BdmaV1ExtendRegs::block));
static_assert(offsetof(BdmaV1ExtendRegs::Block<MmioWord>, ISR) == BdmaV1ExtendRegs::Isr::reg.offset &&
              offsetof(BdmaV1ExtendRegs::Channel<MmioWord>, CMAR) == BdmaV1ExtendRegs::Cmar::reg.offset &&
              sizeof(BdmaV1ExtendRegs::Channel<MmioWord>) == BdmaV1ExtendRegs::per_channel.stride &&
              sizeof(BdmaV1ExtendRegs::Block<MmioWord>) == BdmaV1ExtendRegs::block.size,
              "the map and the description put a register at one offset");

} // namespace brio
