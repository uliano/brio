/*
 * tamp_g0.hpp
 *
 * The registers of ST's tamper block, the version of the STM32G0 and the
 * STM32G4: three tamper inputs with their digital filter, the internal
 * tampers, and the backup registers, which keep their words on VBAT and
 * lose them to a tamper. This file is the description the driver
 * (brio/st/tamp_g0.hpp), the host's model (brio/host/sim_tamp_g0.hpp) and
 * the suite are written against, in the words of util/register.hpp.
 *
 * The source is the manual, read in two copies that agree: RM0444 Rev 6
 * section 31.6 (STM32G0) and RM0440 Rev 9 section 38.6 (STM32G4). Section
 * numbers below are RM0444's; RM0440's 38.6.n is 31.6.n. The two differ in
 * the number of backup registers: 5 on every STM32G0, 32 or 16 on the
 * STM32G4 (RM0440 38.1). The description has all 32; a chip's table says
 * how many it has. The device headers and the SVD files of both families
 * were compared with it field by field (test/st_registers says how, and
 * lists where one of them disagrees and which source is right).
 */

#pragma once

#include <stddef.h>

#include "util/register.hpp"

namespace brio {

struct TampG0Regs {
    static constexpr Lock tamp1_on{"TAMP1E", 0x00, 1u << 0};
    static constexpr Lock tamp2_on{"TAMP2E", 0x00, 1u << 1};
    static constexpr Lock tamp3_on{"TAMP3E", 0x00, 1u << 2};
    static constexpr Lock tamp_on{"TAMPxE", 0x00, 7u << 0};

    /// Control register 1 (31.6.1): the enables. The internal tampers are
    /// on after a backup domain reset.
    struct Cr1 {
        static constexpr Field tamp1e{"TAMP1E", 0};
        static constexpr Field tamp2e{"TAMP2E", 1};
        static constexpr Field tamp3e{"TAMP3E", 2};
        static constexpr Field itamp3e{"ITAMP3E", 18};               ///< the LSE's clock security system
        static constexpr Field itamp4e{"ITAMP4E", 19};               ///< the HSE's
        static constexpr Field itamp5e{"ITAMP5E", 20};               ///< the calendar's overflow
        static constexpr Field itamp6e{"ITAMP6E", 21};               ///< ST's own, at manufacturing
        static constexpr Field fields[]{tamp1e, tamp2e, tamp3e, itamp3e, itamp4e, itamp5e, itamp6e};
        static constexpr Register reg{"CR1", 0x00, 0xFFFF'0000, fields};
    };

    /// Control register 2 (31.6.2).
    struct Cr2 {
        static constexpr Field tamp1noer{"TAMP1NOER", 0};            ///< the backup registers survive it
        static constexpr Field tamp2noer{"TAMP2NOER", 1};
        static constexpr Field tamp3noer{"TAMP3NOER", 2};
        static constexpr Field tamp1msk{"TAMP1MSK", 16};             ///< a trigger without flag nor erase
        static constexpr Field tamp2msk{"TAMP2MSK", 17};
        static constexpr Field tamp3msk{"TAMP3MSK", 18};
        static constexpr Field tamp1trg{"TAMP1TRG", 24, 1, tamp1_on};
        static constexpr Field tamp2trg{"TAMP2TRG", 25, 1, tamp2_on};
        static constexpr Field tamp3trg{"TAMP3TRG", 26, 1, tamp3_on};
        static constexpr Field fields[]{tamp1noer, tamp2noer, tamp3noer, tamp1msk, tamp2msk,
                                        tamp3msk,  tamp1trg,  tamp2trg,  tamp3trg};
        static constexpr Register reg{"CR2", 0x04, 0x0000'0000, fields};
    };

    /// Filter control register (31.6.3): one filter for every input.
    struct Fltcr {
        static constexpr Field tampfreq{"TAMPFREQ", 0, 3, tamp_on};  ///< a sample every RTCCLK / 2^(15 - n)
        static constexpr Field tampflt{"TAMPFLT", 3, 2, tamp_on};    ///< 0 = on an edge; 2, 4, 8 samples
        static constexpr Field tampprch{"TAMPPRCH", 5, 2, tamp_on};  ///< the pull-up before a sample: 1, 2, 4, 8 RTCCLK
        static constexpr Field tamppudis{"TAMPPUDIS", 7, 1, tamp_on};
        static constexpr Field fields[]{tampfreq, tampflt, tampprch, tamppudis};
        static constexpr Register reg{"FLTCR", 0x0C, 0x0000'0000, fields};
    };

    /// Interrupt enables (31.6.4).
    struct Ier {
        static constexpr Field tamp1ie{"TAMP1IE", 0};
        static constexpr Field tamp2ie{"TAMP2IE", 1};
        static constexpr Field tamp3ie{"TAMP3IE", 2};
        static constexpr Field itamp3ie{"ITAMP3IE", 18};
        static constexpr Field itamp4ie{"ITAMP4IE", 19};
        static constexpr Field itamp5ie{"ITAMP5IE", 20};
        static constexpr Field itamp6ie{"ITAMP6IE", 21};
        static constexpr Field fields[]{tamp1ie, tamp2ie, tamp3ie, itamp3ie, itamp4ie, itamp5ie, itamp6ie};
        static constexpr Register reg{"IER", 0x2C, 0x0000'0000, fields};
    };

    /// The flags (31.6.5), the same through the interrupt enables (31.6.6),
    /// and the ones that clear them (31.6.7).
    struct Sr {
        static constexpr Field tamp1f{"TAMP1F", 0, 1, Access::r};
        static constexpr Field tamp2f{"TAMP2F", 1, 1, Access::r};
        static constexpr Field tamp3f{"TAMP3F", 2, 1, Access::r};
        static constexpr Field itamp3f{"ITAMP3F", 18, 1, Access::r};
        static constexpr Field itamp4f{"ITAMP4F", 19, 1, Access::r};
        static constexpr Field itamp5f{"ITAMP5F", 20, 1, Access::r};
        static constexpr Field itamp6f{"ITAMP6F", 21, 1, Access::r};
        static constexpr Field fields[]{tamp1f, tamp2f, tamp3f, itamp3f, itamp4f, itamp5f, itamp6f};
        static constexpr Register reg{"SR", 0x30, 0x0000'0000, fields};
    };
    struct Misr {
        static constexpr Field tamp1mf{"TAMP1MF", 0, 1, Access::r};
        static constexpr Field tamp2mf{"TAMP2MF", 1, 1, Access::r};
        static constexpr Field tamp3mf{"TAMP3MF", 2, 1, Access::r};
        static constexpr Field itamp3mf{"ITAMP3MF", 18, 1, Access::r};
        static constexpr Field itamp4mf{"ITAMP4MF", 19, 1, Access::r};
        static constexpr Field itamp5mf{"ITAMP5MF", 20, 1, Access::r};
        static constexpr Field itamp6mf{"ITAMP6MF", 21, 1, Access::r};
        static constexpr Field fields[]{tamp1mf, tamp2mf, tamp3mf, itamp3mf, itamp4mf, itamp5mf, itamp6mf};
        static constexpr Register reg{"MISR", 0x34, 0x0000'0000, fields};
    };
    struct Scr {
        static constexpr Field ctamp1f{"CTAMP1F", 0, 1, Access::w};
        static constexpr Field ctamp2f{"CTAMP2F", 1, 1, Access::w};
        static constexpr Field ctamp3f{"CTAMP3F", 2, 1, Access::w};
        static constexpr Field citamp3f{"CITAMP3F", 18, 1, Access::w};
        static constexpr Field citamp4f{"CITAMP4F", 19, 1, Access::w};
        static constexpr Field citamp5f{"CITAMP5F", 20, 1, Access::w};
        static constexpr Field citamp6f{"CITAMP6F", 21, 1, Access::w};
        static constexpr Field fields[]{ctamp1f, ctamp2f, ctamp3f, citamp3f, citamp4f, citamp5f, citamp6f};
        static constexpr Register reg{"SCR", 0x3C, 0x0000'0000, fields};
    };

    /// The backup registers (31.6.8).
    struct Bkpr {
        static constexpr Field bkp{"BKP", 0, 32};
        static constexpr Field fields[]{bkp};
        static constexpr Register reg{"BKPR", 0x100, 0x0000'0000, fields, Repeat{32, 0x04, 0}};
    };

    static constexpr Register registers[]{Cr1::reg, Cr2::reg,  Fltcr::reg, Ier::reg,
                                          Sr::reg,  Misr::reg, Scr::reg,   Bkpr::reg};
    static constexpr RegisterBlock block{"tamp_g0", 0x180, registers};

    /// The block's map: `Word` is a memory-mapped register on a chip and a
    /// model's word on the host.
    template <typename Word>
    struct Block {
        Word CR1;
        Word CR2;
        Word RESERVED0;
        Word FLTCR;
        Word RESERVED1[7];
        Word IER;
        Word SR;
        Word MISR;
        Word RESERVED2;
        Word SCR;
        Word RESERVED3[48];
        Word BKPR[32];
    };
};

static_assert(well_formed(TampG0Regs::block));
static_assert(TampG0Regs::tamp1_on.mask == TampG0Regs::Cr1::tamp1e && TampG0Regs::tamp2_on.mask == TampG0Regs::Cr1::tamp2e &&
              TampG0Regs::tamp3_on.mask == TampG0Regs::Cr1::tamp3e);
static_assert(offsetof(TampG0Regs::Block<MmioWord>, IER) == TampG0Regs::Ier::reg.offset &&
              offsetof(TampG0Regs::Block<MmioWord>, SCR) == TampG0Regs::Scr::reg.offset &&
              offsetof(TampG0Regs::Block<MmioWord>, BKPR) == TampG0Regs::Bkpr::reg.offset &&
              sizeof(TampG0Regs::Block<MmioWord>) == TampG0Regs::block.size,
              "the map and the description put a register at one offset");

} // namespace brio
