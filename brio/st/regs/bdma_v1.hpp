/*
 * bdma_v1.hpp
 *
 * The registers of ST's basic DMA controller, version 1: up to eight
 * channels, each one block at a time between two addresses, with no FIFO
 * and no burst. The STM32G0 and the STM32G4 carry it, with a request
 * multiplexer in front of it (regs/dmamux_v1.hpp). This file is the
 * description the driver (brio/st/bdma_v1.hpp), the host's model
 * (brio/host/sim_bdma_v1.hpp) and the bench suite are written against, in
 * the words of util/register.hpp.
 *
 * The source is the manual, read in two copies that agree word for word
 * but for the number of channels: RM0444 Rev 6 section 10.6 (STM32G0,
 * seven channels at most) and RM0440 Rev 9 section 12.6 (STM32G4, eight).
 * Section numbers below are RM0444's; RM0440's 12.n is 10.n. The device
 * headers and the SVD files of both families were compared with it field
 * by field (test/st_registers says how, and lists where one of them
 * disagrees and which source is right).
 *
 * The block is described with the eight channels its two flag registers
 * have room for. A controller with fewer (a table's answer, BdmaV1Chip)
 * has nothing at the others' addresses.
 *
 * One lock, a channel's own EN, in the manual's two strengths. CCR's
 * configuration fields and the count are "read-only when the channel is
 * enabled" (10.6.3, 10.6.4). CIRC, the three interrupt enables and the two
 * addresses "must not be written when the channel is enabled" (10.6.3,
 * 10.6.5, 10.6.6), and the note that says so of CIRC and the enables adds
 * that they are not read-only: such a write lands. The model
 * (brio/host/sim_bdma_v1.hpp) knows which is which.
 */

#pragma once

#include <stddef.h>

#include "util/register.hpp"

namespace brio {

struct BdmaV1Regs {
    /// The channels the two flag registers have room for.
    static constexpr uint8_t channels_most = 8;
    /// Each channel's group in ISR and IFCR: four bits, channel 1's lowest.
    static constexpr uint8_t flags_each = 4;
    static constexpr Repeat per_channel{channels_most, 0x14, 1};

    static constexpr Lock enabled{"EN", 0x08, 1u << 0};

    /// Interrupt status register (10.6.1). A driver names channel 1's four
    /// and shifts by flags_each a channel.
    struct Isr {
        static constexpr Field gif{"GIF1", 0, 1, Access::r};      ///< any of the three below
        static constexpr Field tcif{"TCIF1", 1, 1, Access::r};    ///< the block has ended
        static constexpr Field htif{"HTIF1", 2, 1, Access::r};    ///< half of it has
        static constexpr Field teif{"TEIF1", 3, 1, Access::r};    ///< a bus error: the channel stopped itself
        static constexpr Field fields[]{gif,
                                        tcif,
                                        htif,
                                        teif,
                                        {"GIF2", 4, 1, Access::r},
                                        {"TCIF2", 5, 1, Access::r},
                                        {"HTIF2", 6, 1, Access::r},
                                        {"TEIF2", 7, 1, Access::r},
                                        {"GIF3", 8, 1, Access::r},
                                        {"TCIF3", 9, 1, Access::r},
                                        {"HTIF3", 10, 1, Access::r},
                                        {"TEIF3", 11, 1, Access::r},
                                        {"GIF4", 12, 1, Access::r},
                                        {"TCIF4", 13, 1, Access::r},
                                        {"HTIF4", 14, 1, Access::r},
                                        {"TEIF4", 15, 1, Access::r},
                                        {"GIF5", 16, 1, Access::r},
                                        {"TCIF5", 17, 1, Access::r},
                                        {"HTIF5", 18, 1, Access::r},
                                        {"TEIF5", 19, 1, Access::r},
                                        {"GIF6", 20, 1, Access::r},
                                        {"TCIF6", 21, 1, Access::r},
                                        {"HTIF6", 22, 1, Access::r},
                                        {"TEIF6", 23, 1, Access::r},
                                        {"GIF7", 24, 1, Access::r},
                                        {"TCIF7", 25, 1, Access::r},
                                        {"HTIF7", 26, 1, Access::r},
                                        {"TEIF7", 27, 1, Access::r},
                                        {"GIF8", 28, 1, Access::r},
                                        {"TCIF8", 29, 1, Access::r},
                                        {"HTIF8", 30, 1, Access::r},
                                        {"TEIF8", 31, 1, Access::r}};
        static constexpr Register reg{"ISR", 0x00, 0x0000'0000, fields};
    };

    /// Interrupt flag clear register (10.6.2): 1 clears the flag of the
    /// same place in ISR; CGIF clears the channel's four.
    struct Ifcr {
        static constexpr Field cgif{"CGIF1", 0, 1, Access::w};
        static constexpr Field ctcif{"CTCIF1", 1, 1, Access::w};
        static constexpr Field chtif{"CHTIF1", 2, 1, Access::w};
        static constexpr Field cteif{"CTEIF1", 3, 1, Access::w};
        static constexpr Field fields[]{cgif,
                                        ctcif,
                                        chtif,
                                        cteif,
                                        {"CGIF2", 4, 1, Access::w},
                                        {"CTCIF2", 5, 1, Access::w},
                                        {"CHTIF2", 6, 1, Access::w},
                                        {"CTEIF2", 7, 1, Access::w},
                                        {"CGIF3", 8, 1, Access::w},
                                        {"CTCIF3", 9, 1, Access::w},
                                        {"CHTIF3", 10, 1, Access::w},
                                        {"CTEIF3", 11, 1, Access::w},
                                        {"CGIF4", 12, 1, Access::w},
                                        {"CTCIF4", 13, 1, Access::w},
                                        {"CHTIF4", 14, 1, Access::w},
                                        {"CTEIF4", 15, 1, Access::w},
                                        {"CGIF5", 16, 1, Access::w},
                                        {"CTCIF5", 17, 1, Access::w},
                                        {"CHTIF5", 18, 1, Access::w},
                                        {"CTEIF5", 19, 1, Access::w},
                                        {"CGIF6", 20, 1, Access::w},
                                        {"CTCIF6", 21, 1, Access::w},
                                        {"CHTIF6", 22, 1, Access::w},
                                        {"CTEIF6", 23, 1, Access::w},
                                        {"CGIF7", 24, 1, Access::w},
                                        {"CTCIF7", 25, 1, Access::w},
                                        {"CHTIF7", 26, 1, Access::w},
                                        {"CTEIF7", 27, 1, Access::w},
                                        {"CGIF8", 28, 1, Access::w},
                                        {"CTCIF8", 29, 1, Access::w},
                                        {"CHTIF8", 30, 1, Access::w},
                                        {"CTEIF8", 31, 1, Access::w}};
        static constexpr Register reg{"IFCR", 0x04, 0x0000'0000, fields};
    };

    /// Channel x configuration register (10.6.3).
    struct Ccr {
        static constexpr Field en{"EN", 0};
        static constexpr Field tcie{"TCIE", 1, 1, enabled};
        static constexpr Field htie{"HTIE", 2, 1, enabled};
        static constexpr Field teie{"TEIE", 3, 1, enabled};
        static constexpr Field dir{"DIR", 4, 1, enabled};         ///< 0: CPAR is read, 1: CMAR is
        static constexpr Field circ{"CIRC", 5, 1, enabled};
        static constexpr Field pinc{"PINC", 6, 1, enabled};
        static constexpr Field minc{"MINC", 7, 1, enabled};
        static constexpr Field psize{"PSIZE", 8, 2, enabled};     ///< 8, 16, 32 bits; 3 is reserved
        static constexpr Field msize{"MSIZE", 10, 2, enabled};
        static constexpr Field pl{"PL", 12, 2, enabled};
        static constexpr Field mem2mem{"MEM2MEM", 14, 1, enabled};
        static constexpr Field fields[]{en, tcie, htie, teie, dir, circ, pinc, minc, psize, msize, pl, mem2mem};
        static constexpr Register reg{"CCR", 0x08, 0x0000'0000, fields, per_channel};
    };

    /// Channel x number of data to transfer (10.6.4): what is left of the
    /// block, counted down after each write to the destination.
    struct Cndtr {
        static constexpr Field ndt{"NDT", 0, 16, enabled};
        static constexpr Field fields[]{ndt};
        static constexpr Register reg{"CNDTR", 0x0C, 0x0000'0000, fields, per_channel};
    };

    /// Channel x peripheral address and memory address (10.6.5, 10.6.6):
    /// the block's two starts, which the channel does not move.
    struct Cpar {
        static constexpr Field pa{"PA", 0, 32, enabled};
        static constexpr Field fields[]{pa};
        static constexpr Register reg{"CPAR", 0x10, 0x0000'0000, fields, per_channel};
    };
    struct Cmar {
        static constexpr Field ma{"MA", 0, 32, enabled};
        static constexpr Field fields[]{ma};
        static constexpr Register reg{"CMAR", 0x14, 0x0000'0000, fields, per_channel};
    };

    static constexpr Register registers[]{Isr::reg, Ifcr::reg, Ccr::reg, Cndtr::reg, Cpar::reg, Cmar::reg};
    static constexpr RegisterBlock block{"bdma_v1", 0xA8, registers};

    /// The block's map: `Word` is a memory-mapped register on a chip and a
    /// model's word on the host.
    template <typename Word>
    struct Channel {
        Word CCR;
        Word CNDTR;
        Word CPAR;
        Word CMAR;
        uint32_t reserved;
    };
    template <typename Word>
    struct Block {
        Word ISR;
        Word IFCR;
        Channel<Word> channel[channels_most];   ///< channel x at [x - 1]
    };
};

static_assert(well_formed(BdmaV1Regs::block));
static_assert(BdmaV1Regs::enabled.mask == BdmaV1Regs::Ccr::en &&
              BdmaV1Regs::enabled.offset == BdmaV1Regs::Ccr::reg.offset);
static_assert(offsetof(BdmaV1Regs::Block<MmioWord>, channel) == BdmaV1Regs::Ccr::reg.offset &&
              offsetof(BdmaV1Regs::Channel<MmioWord>, CMAR) ==
                  BdmaV1Regs::Cmar::reg.offset - BdmaV1Regs::Ccr::reg.offset &&
              sizeof(BdmaV1Regs::Channel<MmioWord>) == BdmaV1Regs::per_channel.stride &&
              sizeof(BdmaV1Regs::Block<MmioWord>) == BdmaV1Regs::block.size,
              "the map and the description put a register at one offset");

} // namespace brio
