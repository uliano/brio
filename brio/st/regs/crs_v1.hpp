/*
 * crs_v1.hpp
 *
 * The registers of ST's clock recovery system, version 1: the loop that trims
 * the HSI48 against a reference. The STM32G0B1 and G0C1, the STM32G4 and the
 * STM32H5 carry it. This file is the description the driver
 * (brio/st/crs_v1.hpp), the host's model (brio/host/sim_crs_v1.hpp) and the
 * suite are written against, in the words of util/register.hpp. The sources
 * are RM0444 Rev 6 section 6.7, RM0440 Rev 9 section 8.7 and RM0481 Rev 5
 * section 12.7, which agree but for one field: TRIM has seven bits and stands
 * at 64 out of reset on the STM32G0 and the STM32G4, six bits and 32 on the
 * STM32H5. The description is therefore a template over that width:
 * CrsV1Regs is the wider, CrsV1t6Regs (brio/st/regs/crs_v1t6.hpp) the
 * narrower.
 *
 * What no field says: with AUTOTRIMEN set TRIM is the hardware's, and a write
 * leaves it as it is. A read-modify-write of CR is therefore no fault while
 * the loop moves the trim.
 */

#pragma once

#include <stddef.h>

#include "util/register.hpp"

namespace brio {

template <uint8_t trim_bits>
struct CrsV1RegsOf {
    /// CFGR is write-protected while the counter runs (8.7.2).
    static constexpr Lock counting{"CEN", 0x00, 1u << 5};

    /// Control register (8.7.1).
    struct Cr {
        static constexpr Field syncokie{"SYNCOKIE", 0};
        static constexpr Field syncwarnie{"SYNCWARNIE", 1};
        static constexpr Field errie{"ERRIE", 2};
        static constexpr Field esyncie{"ESYNCIE", 3};
        static constexpr Field cen{"CEN", 5};                   ///< the frequency error counter
        static constexpr Field autotrimen{"AUTOTRIMEN", 6};     ///< TRIM is the hardware's
        static constexpr Field swsync{"SWSYNC", 7, 1, Access::rs};   ///< a SYNC by software; clears itself
        static constexpr Field trim{"TRIM", 8, trim_bits};      ///< higher is faster
        static constexpr Field fields[]{syncokie, syncwarnie, errie, esyncie, cen, autotrimen, swsync, trim};
        static constexpr Register reg{"CR", 0x00, 1u << (8 + trim_bits - 1), fields};
    };

    /// Configuration register (8.7.2).
    struct Cfgr {
        static constexpr Field reload{"RELOAD", 0, 16, Access::rw, &counting};
        static constexpr Field felim{"FELIM", 16, 8, Access::rw, &counting};
        static constexpr Field syncdiv{"SYNCDIV", 24, 3, Access::rw, &counting};   ///< the reference over 2^n
        static constexpr Field syncsrc{"SYNCSRC", 28, 2, Access::rw, &counting};   ///< 0 a pad, 1 the LSE, 2 the USB's SOF
        static constexpr Field syncpol{"SYNCPOL", 31, 1, Access::rw, &counting};   ///< 1 = the falling edge
        static constexpr Field fields[]{reload, felim, syncdiv, syncsrc, syncpol};
        static constexpr Register reg{"CFGR", 0x04, 0x2022'BB7F, fields};
    };

    /// Interrupt and status register (8.7.3).
    struct Isr {
        static constexpr Field syncokf{"SYNCOKF", 0, 1, Access::r};       ///< a SYNC, the error under 3 x FELIM
        static constexpr Field syncwarnf{"SYNCWARNF", 1, 1, Access::r};   ///< a SYNC, 3 x FELIM or more, under 128 x
        static constexpr Field errf{"ERRF", 2, 1, Access::r};             ///< the OR of the three errors
        static constexpr Field esyncf{"ESYNCF", 3, 1, Access::r};         ///< the counter reached zero
        static constexpr Field syncerr{"SYNCERR", 8, 1, Access::r};       ///< a SYNC 128 x FELIM or more too early
        static constexpr Field syncmiss{"SYNCMISS", 9, 1, Access::r};     ///< none by 128 x FELIM past zero
        static constexpr Field trimovf{"TRIMOVF", 10, 1, Access::r};      ///< the trim stopped at an end of its range
        static constexpr Field fedir{"FEDIR", 15, 1, Access::r};          ///< 1 = the oscillator is slow
        static constexpr Field fecap{"FECAP", 16, 16, Access::r};         ///< the counter at the last SYNC
        static constexpr Field fields[]{syncokf, syncwarnf, errf, esyncf, syncerr, syncmiss, trimovf, fedir, fecap};
        static constexpr Register reg{"ISR", 0x08, 0x0000'0000, fields};
    };

    /// Interrupt flag clear register (8.7.4): writing 1 clears.
    struct Icr {
        static constexpr Field syncokc{"SYNCOKC", 0, 1, Access::w};
        static constexpr Field syncwarnc{"SYNCWARNC", 1, 1, Access::w};
        static constexpr Field errc{"ERRC", 2, 1, Access::w};             ///< the three errors and their OR
        static constexpr Field esyncc{"ESYNCC", 3, 1, Access::w};
        static constexpr Field fields[]{syncokc, syncwarnc, errc, esyncc};
        static constexpr Register reg{"ICR", 0x0C, 0x0000'0000, fields};
        static constexpr uint32_t all = syncokc | syncwarnc | errc | esyncc;
    };

    static constexpr Register registers[]{Cr::reg, Cfgr::reg, Isr::reg, Icr::reg};

    /// The block's map: `Word` is a memory-mapped register on a chip and a
    /// model's word on the host.
    template <typename Word>
    struct Block {
        Word CR;
        Word CFGR;
        Word ISR;
        Word ICR;
    };
};

struct CrsV1Regs : CrsV1RegsOf<7> {
    static constexpr RegisterBlock block{"crs_v1", 0x10, registers};
};

static_assert(well_formed(CrsV1Regs::block));
static_assert(offsetof(CrsV1Regs::Block<MmioWord>, ISR) == CrsV1Regs::Isr::reg.offset &&
              offsetof(CrsV1Regs::Block<MmioWord>, ICR) == CrsV1Regs::Icr::reg.offset &&
              sizeof(CrsV1Regs::Block<MmioWord>) == CrsV1Regs::block.size,
              "the map and the description put a register at one offset");

} // namespace brio
