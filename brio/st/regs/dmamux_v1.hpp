/*
 * dmamux_v1.hpp
 *
 * The registers of ST's DMA request multiplexer, version 1: which
 * peripheral's request reaches which channel of the DMA controllers behind
 * it, with a synchronization block a channel and four request generators.
 * The STM32G0 and the STM32G4 carry it. This file is the description the
 * driver (brio/st/dmamux_v1.hpp), the host's model
 * (brio/host/sim_dmamux_v1.hpp) and the bench suite are written against, in
 * the words of util/register.hpp.
 *
 * The source is the manual, read in two copies that agree word for word
 * but for the number of channels: RM0444 Rev 6 section 11.6 (STM32G0) and
 * RM0440 Rev 9 section 13.6 (STM32G4). Section numbers below are RM0444's;
 * RM0440's 13.n is 11.n. The device headers and the SVD files of both
 * families were compared with it field by field (test/st_registers says
 * how, and lists where one of them disagrees and which source is right).
 *
 * The block is described with the sixteen channels 11.6.2's flag register
 * has room for. A part with fewer (a table's answer, DmamuxV1Chip) has
 * nothing at the others' addresses. The manual names the channel registers
 * CxCR and the generators' RGxCR; they are CCR0.. and RGCR0.. here.
 *
 * The locks: NBREQ "must only be written when both SE and EGE bits are
 * low" (11.6.1), GNBREQ "must be written only when GE bit is disabled"
 * (11.6.4), and 11.4.5 says that nothing in the hardware protects it.
 */

#pragma once

#include <stddef.h>

#include "util/register.hpp"

namespace brio {

struct DmamuxV1Regs {
    static constexpr uint8_t channels_most = 16;
    static constexpr uint8_t generators = 4;
    static constexpr Repeat per_channel{channels_most, 0x04, 0};
    static constexpr Repeat per_generator{generators, 0x04, 0};

    static constexpr Lock counting{"SE or EGE", 0x000, (1u << 16) | (1u << 9)};
    static constexpr Lock generating{"GE", 0x100, 1u << 16};

    /// Channel x configuration register (11.6.1).
    struct Ccr {
        static constexpr Field dmareq_id{"DMAREQ_ID", 0, 7};      ///< the request routed; 0 is none
        static constexpr Field soie{"SOIE", 8};
        static constexpr Field ege{"EGE", 9};                     ///< an event at each reload of the counter
        static constexpr Field se{"SE", 16};
        static constexpr Field spol{"SPOL", 17, 2};               ///< none, rising, falling, both
        static constexpr Field nbreq{"NBREQ", 19, 5, counting};   ///< the requests let through, less one
        static constexpr Field sync_id{"SYNC_ID", 24, 5};
        static constexpr Field fields[]{dmareq_id, soie, ege, se, spol, nbreq, sync_id};
        static constexpr Register reg{"CCR", 0x000, 0x0000'0000, fields, per_channel};
    };

    /// Synchronization overrun flags, one a channel (11.6.2), and the
    /// register that clears them by writing 1 (11.6.3).
    struct Csr {
        static constexpr Field sof{"SOF", 0, 16, Access::r};
        static constexpr Field fields[]{sof};
        static constexpr Register reg{"CSR", 0x080, 0x0000'0000, fields};
    };
    struct Cfr {
        static constexpr Field csof{"CSOF", 0, 16, Access::w};
        static constexpr Field fields[]{csof};
        static constexpr Register reg{"CFR", 0x084, 0x0000'0000, fields};
    };

    /// Request generator x configuration register (11.6.4).
    struct Rgcr {
        static constexpr Field sig_id{"SIG_ID", 0, 5};
        static constexpr Field oie{"OIE", 8};
        static constexpr Field ge{"GE", 16};
        static constexpr Field gpol{"GPOL", 17, 2};
        static constexpr Field gnbreq{"GNBREQ", 19, 5, generating};
        static constexpr Field fields[]{sig_id, oie, ge, gpol, gnbreq};
        static constexpr Register reg{"RGCR", 0x100, 0x0000'0000, fields, per_generator};
    };

    /// Trigger overrun flags, one a generator (11.6.5), and their clear
    /// (11.6.6).
    struct Rgsr {
        static constexpr Field of{"OF", 0, 4, Access::r};
        static constexpr Field fields[]{of};
        static constexpr Register reg{"RGSR", 0x140, 0x0000'0000, fields};
    };
    struct Rgcfr {
        static constexpr Field cof{"COF", 0, 4, Access::w};
        static constexpr Field fields[]{cof};
        static constexpr Register reg{"RGCFR", 0x144, 0x0000'0000, fields};
    };

    static constexpr Register registers[]{Ccr::reg, Csr::reg, Cfr::reg, Rgcr::reg, Rgsr::reg, Rgcfr::reg};
    static constexpr RegisterBlock block{"dmamux_v1", 0x148, registers};

    /// The block's map: `Word` is a memory-mapped register on a chip and a
    /// model's word on the host.
    template <typename Word>
    struct Block {
        Word CCR[channels_most];
        uint32_t reserved0[16];
        Word CSR;
        Word CFR;
        uint32_t reserved1[30];
        Word RGCR[generators];
        uint32_t reserved2[12];
        Word RGSR;
        Word RGCFR;
    };
};

static_assert(well_formed(DmamuxV1Regs::block));
static_assert(DmamuxV1Regs::counting.mask == (DmamuxV1Regs::Ccr::se | DmamuxV1Regs::Ccr::ege) &&
              DmamuxV1Regs::generating.mask == DmamuxV1Regs::Rgcr::ge &&
              DmamuxV1Regs::generating.offset == DmamuxV1Regs::Rgcr::reg.offset);
static_assert(offsetof(DmamuxV1Regs::Block<MmioWord>, CSR) == DmamuxV1Regs::Csr::reg.offset &&
              offsetof(DmamuxV1Regs::Block<MmioWord>, RGCR) == DmamuxV1Regs::Rgcr::reg.offset &&
              offsetof(DmamuxV1Regs::Block<MmioWord>, RGSR) == DmamuxV1Regs::Rgsr::reg.offset &&
              sizeof(DmamuxV1Regs::Block<MmioWord>) == DmamuxV1Regs::block.size,
              "the map and the description put a register at one offset");

} // namespace brio
