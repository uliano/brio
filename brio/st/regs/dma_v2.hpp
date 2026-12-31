/*
 * dma_v2.hpp
 *
 * The registers of ST's DMA controller, version 2: eight streams, each one
 * block at a time between a peripheral and a memory (or two memories), with
 * a FIFO of four words in the middle and a request picked among eight. The
 * STM32F4 carries it. This file is the description the driver
 * (brio/st/dma_v2.hpp), the host's model (brio/host/sim_dma_v2.hpp) and the
 * bench suite are written against, in the words of util/register.hpp.
 *
 * The source is RM0090 Rev 22 section 10.5 (STM32F405 to F439); the section
 * numbers below are its. Section 9.5 of RM0390 Rev 6 (STM32F446), of RM0383
 * Rev 4 (STM32F411), of RM0368 Rev 5 (STM32F401) and of RM0386 Rev 6
 * (STM32F469) describes the same registers. The device headers and the SVD files of the
 * family were compared with it field by field (test/st_registers says how,
 * and lists where one of them disagrees and which source is right).
 *
 * One lock, a stream's own EN, in the manual's two strengths. Most of SxCR,
 * the threshold and the direct mode, the count and the peripheral address
 * "can be written only if EN is 0". CIRC and the interrupt enables carry no
 * such sentence of their own, but EN's does speak of them: "it is forbidden
 * to write these registers when the EN bit is read as 1" (10.5.5), said of
 * the configuration and the FIFO registers whole. The two memory addresses
 * have a rule no lock here can say: of the two, a running stream leaves
 * writable the one it is not using (10.5.8, 10.5.9). The model
 * (brio/host/sim_dma_v2.hpp) judges each by its own sentence.
 */

#pragma once

#include <stddef.h>

#include "util/register.hpp"

namespace brio {

struct DmaV2Regs {
    static constexpr uint8_t stream_count = 8;
    static constexpr Repeat per_stream{stream_count, 0x18, 0};

    static constexpr Lock enabled{"EN", 0x10, 1u << 0};

    /// Where stream s's group of six bits starts in its status register: the
    /// first four streams are in LISR, the others in HISR in the same places,
    /// and the two clear registers are laid out alike.
    static constexpr uint8_t flags_at(uint8_t s) {
        constexpr uint8_t at[4]{0, 6, 16, 22};
        return at[s % 4u];
    }

    /// Low interrupt status register (10.5.1), streams 0 to 3. A driver names
    /// stream 0's five flags and shifts by flags_at().
    struct Lisr {
        static constexpr Field feif{"FEIF0", 0, 1, Access::r};    ///< FIFO under- or overrun, or a burst its threshold cannot feed
        static constexpr Field dmeif{"DMEIF0", 2, 1, Access::r};  ///< direct mode: an item found the one before it still waiting
        static constexpr Field teif{"TEIF0", 3, 1, Access::r};    ///< a bus error: the stream stopped itself
        static constexpr Field htif{"HTIF0", 4, 1, Access::r};    ///< half of the block is done
        static constexpr Field tcif{"TCIF0", 5, 1, Access::r};    ///< the block has ended
        static constexpr Field fields[]{feif,
                                        dmeif,
                                        teif,
                                        htif,
                                        tcif,
                                        {"FEIF1", 6, 1, Access::r},
                                        {"DMEIF1", 8, 1, Access::r},
                                        {"TEIF1", 9, 1, Access::r},
                                        {"HTIF1", 10, 1, Access::r},
                                        {"TCIF1", 11, 1, Access::r},
                                        {"FEIF2", 16, 1, Access::r},
                                        {"DMEIF2", 18, 1, Access::r},
                                        {"TEIF2", 19, 1, Access::r},
                                        {"HTIF2", 20, 1, Access::r},
                                        {"TCIF2", 21, 1, Access::r},
                                        {"FEIF3", 22, 1, Access::r},
                                        {"DMEIF3", 24, 1, Access::r},
                                        {"TEIF3", 25, 1, Access::r},
                                        {"HTIF3", 26, 1, Access::r},
                                        {"TCIF3", 27, 1, Access::r}};
        static constexpr Register reg{"LISR", 0x00, 0x0000'0000, fields};
    };

    /// High interrupt status register (10.5.2), streams 4 to 7.
    struct Hisr {
        static constexpr Field fields[]{{"FEIF4", 0, 1, Access::r},
                                        {"DMEIF4", 2, 1, Access::r},
                                        {"TEIF4", 3, 1, Access::r},
                                        {"HTIF4", 4, 1, Access::r},
                                        {"TCIF4", 5, 1, Access::r},
                                        {"FEIF5", 6, 1, Access::r},
                                        {"DMEIF5", 8, 1, Access::r},
                                        {"TEIF5", 9, 1, Access::r},
                                        {"HTIF5", 10, 1, Access::r},
                                        {"TCIF5", 11, 1, Access::r},
                                        {"FEIF6", 16, 1, Access::r},
                                        {"DMEIF6", 18, 1, Access::r},
                                        {"TEIF6", 19, 1, Access::r},
                                        {"HTIF6", 20, 1, Access::r},
                                        {"TCIF6", 21, 1, Access::r},
                                        {"FEIF7", 22, 1, Access::r},
                                        {"DMEIF7", 24, 1, Access::r},
                                        {"TEIF7", 25, 1, Access::r},
                                        {"HTIF7", 26, 1, Access::r},
                                        {"TCIF7", 27, 1, Access::r}};
        static constexpr Register reg{"HISR", 0x04, 0x0000'0000, fields};
    };

    /// Low interrupt flag clear register (10.5.3): 1 clears the flag of the
    /// same place in LISR.
    struct Lifcr {
        static constexpr Field cfeif{"CFEIF0", 0, 1, Access::w};
        static constexpr Field cdmeif{"CDMEIF0", 2, 1, Access::w};
        static constexpr Field cteif{"CTEIF0", 3, 1, Access::w};
        static constexpr Field chtif{"CHTIF0", 4, 1, Access::w};
        static constexpr Field ctcif{"CTCIF0", 5, 1, Access::w};
        static constexpr Field fields[]{cfeif,
                                        cdmeif,
                                        cteif,
                                        chtif,
                                        ctcif,
                                        {"CFEIF1", 6, 1, Access::w},
                                        {"CDMEIF1", 8, 1, Access::w},
                                        {"CTEIF1", 9, 1, Access::w},
                                        {"CHTIF1", 10, 1, Access::w},
                                        {"CTCIF1", 11, 1, Access::w},
                                        {"CFEIF2", 16, 1, Access::w},
                                        {"CDMEIF2", 18, 1, Access::w},
                                        {"CTEIF2", 19, 1, Access::w},
                                        {"CHTIF2", 20, 1, Access::w},
                                        {"CTCIF2", 21, 1, Access::w},
                                        {"CFEIF3", 22, 1, Access::w},
                                        {"CDMEIF3", 24, 1, Access::w},
                                        {"CTEIF3", 25, 1, Access::w},
                                        {"CHTIF3", 26, 1, Access::w},
                                        {"CTCIF3", 27, 1, Access::w}};
        static constexpr Register reg{"LIFCR", 0x08, 0x0000'0000, fields};
    };

    /// High interrupt flag clear register (10.5.4).
    struct Hifcr {
        static constexpr Field fields[]{{"CFEIF4", 0, 1, Access::w},
                                        {"CDMEIF4", 2, 1, Access::w},
                                        {"CTEIF4", 3, 1, Access::w},
                                        {"CHTIF4", 4, 1, Access::w},
                                        {"CTCIF4", 5, 1, Access::w},
                                        {"CFEIF5", 6, 1, Access::w},
                                        {"CDMEIF5", 8, 1, Access::w},
                                        {"CTEIF5", 9, 1, Access::w},
                                        {"CHTIF5", 10, 1, Access::w},
                                        {"CTCIF5", 11, 1, Access::w},
                                        {"CFEIF6", 16, 1, Access::w},
                                        {"CDMEIF6", 18, 1, Access::w},
                                        {"CTEIF6", 19, 1, Access::w},
                                        {"CHTIF6", 20, 1, Access::w},
                                        {"CTCIF6", 21, 1, Access::w},
                                        {"CFEIF7", 22, 1, Access::w},
                                        {"CDMEIF7", 24, 1, Access::w},
                                        {"CTEIF7", 25, 1, Access::w},
                                        {"CHTIF7", 26, 1, Access::w},
                                        {"CTCIF7", 27, 1, Access::w}};
        static constexpr Register reg{"HIFCR", 0x0C, 0x0000'0000, fields};
    };

    /// Stream x configuration register (10.5.5).
    struct Cr {
        static constexpr Field en{"EN", 0};                         ///< cleared too by the hardware, at a block's end or an error
        static constexpr Field dmeie{"DMEIE", 1, 1, enabled};
        static constexpr Field teie{"TEIE", 2, 1, enabled};
        static constexpr Field htie{"HTIE", 3, 1, enabled};
        static constexpr Field tcie{"TCIE", 4, 1, enabled};
        static constexpr Field pfctrl{"PFCTRL", 5, 1, enabled};     ///< the peripheral says when the block ends
        static constexpr Field dir{"DIR", 6, 2, enabled};           ///< 0 peripheral to memory, 1 memory to peripheral, 2 memory to memory
        static constexpr Field circ{"CIRC", 8, 1, enabled};
        static constexpr Field pinc{"PINC", 9, 1, enabled};
        static constexpr Field minc{"MINC", 10, 1, enabled};
        static constexpr Field psize{"PSIZE", 11, 2, enabled};      ///< 8, 16, 32 bits; 3 is reserved
        static constexpr Field msize{"MSIZE", 13, 2, enabled};
        static constexpr Field pincos{"PINCOS", 15, 1, enabled};    ///< the peripheral address steps by four, whatever PSIZE
        static constexpr Field pl{"PL", 16, 2, enabled};
        static constexpr Field dbm{"DBM", 18, 1, enabled};
        static constexpr Field ct{"CT", 19, 1, enabled};            ///< the memory in use, flipped by the hardware
        static constexpr Field pburst{"PBURST", 21, 2, enabled};    ///< 1, 4, 8, 16 beats
        static constexpr Field mburst{"MBURST", 23, 2, enabled};
        static constexpr Field chsel{"CHSEL", 25, 3, enabled};
        static constexpr Field fields[]{en,    dmeie, teie, htie,   tcie, pfctrl, dir, circ,   pinc,   minc,
                                        psize, msize, pincos, pl, dbm,  ct,     pburst, mburst, chsel};
        static constexpr Register reg{"SxCR", 0x10, 0x0000'0000, fields, per_stream};
    };

    /// Stream x number of data register (10.5.6): what is left of the block,
    /// in items of the peripheral's width.
    struct Ndtr {
        static constexpr Field ndt{"NDT", 0, 16, enabled};
        static constexpr Field fields[]{ndt};
        static constexpr Register reg{"SxNDTR", 0x14, 0x0000'0000, fields, per_stream};
    };

    /// Stream x peripheral address (10.5.7) and its two memory addresses
    /// (10.5.8, 10.5.9): the block's starts, which the stream does not move.
    struct Par {
        static constexpr Field pa{"PA", 0, 32, enabled};
        static constexpr Field fields[]{pa};
        static constexpr Register reg{"SxPAR", 0x18, 0x0000'0000, fields, per_stream};
    };
    struct M0ar {
        static constexpr Field m0a{"M0A", 0, 32};    ///< not under EN, but with CT at 1
        static constexpr Field fields[]{m0a};
        static constexpr Register reg{"SxM0AR", 0x1C, 0x0000'0000, fields, per_stream};
    };
    struct M1ar {
        static constexpr Field m1a{"M1A", 0, 32};    ///< not under EN, but with CT at 0
        static constexpr Field fields[]{m1a};
        static constexpr Register reg{"SxM1AR", 0x20, 0x0000'0000, fields, per_stream};
    };

    /// Stream x FIFO control register (10.5.10).
    struct Fcr {
        static constexpr Field fth{"FTH", 0, 2, enabled};           ///< 1/4, 1/2, 3/4, full
        static constexpr Field dmdis{"DMDIS", 2, 1, enabled};       ///< 0: direct mode, the FIFO is not used
        static constexpr Field fs{"FS", 3, 3, Access::r};           ///< the FIFO's level; 4 is empty
        static constexpr Field feie{"FEIE", 7, 1, enabled};
        static constexpr Field fields[]{fth, dmdis, fs, feie};
        static constexpr Register reg{"SxFCR", 0x24, 0x0000'0021, fields, per_stream};
    };

    static constexpr Register registers[]{Lisr::reg, Hisr::reg, Lifcr::reg, Hifcr::reg, Cr::reg,
                                          Ndtr::reg, Par::reg,  M0ar::reg,  M1ar::reg,  Fcr::reg};
    static constexpr RegisterBlock block{"dma_v2", 0xD0, registers};

    /// The block's map: `Word` is a memory-mapped register on a chip and a
    /// model's word on the host.
    template <typename Word>
    struct Stream {
        Word CR;
        Word NDTR;
        Word PAR;
        Word M0AR;
        Word M1AR;
        Word FCR;
    };
    template <typename Word>
    struct Block {
        Word LISR;
        Word HISR;
        Word LIFCR;
        Word HIFCR;
        Stream<Word> stream[stream_count];
    };
};

static_assert(well_formed(DmaV2Regs::block));
static_assert(DmaV2Regs::enabled.mask == DmaV2Regs::Cr::en &&
              DmaV2Regs::enabled.offset == DmaV2Regs::Cr::reg.offset);
static_assert(offsetof(DmaV2Regs::Block<MmioWord>, stream) == DmaV2Regs::Cr::reg.offset &&
              offsetof(DmaV2Regs::Stream<MmioWord>, FCR) == DmaV2Regs::Fcr::reg.offset - DmaV2Regs::Cr::reg.offset &&
              sizeof(DmaV2Regs::Stream<MmioWord>) == DmaV2Regs::per_stream.stride &&
              sizeof(DmaV2Regs::Block<MmioWord>) == DmaV2Regs::block.size,
              "the map and the description put a register at one offset");

} // namespace brio
