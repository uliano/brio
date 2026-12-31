/*
 * lptim_v1b.hpp
 *
 * The registers of ST's low-power timer, version 1b: one 16-bit counter
 * with one autoreload and one compare value, a counter reset (COUNTRST,
 * RSTARE) and a second configuration register that selects the two inputs.
 * The STM32G0 carries it. This file is the description the driver
 * (brio/st/lptim_v1b.hpp), the host's model (brio/host/sim_lptim_v1b.hpp)
 * and the bench suite are written against, in the words of
 * util/register.hpp.
 *
 * The source is RM0444 Rev 6 section 26.7. The device headers and the SVD
 * files of the family were compared with it field by field
 * (test/st_registers says how, and lists where one of them disagrees).
 *
 * The manual splits the registers in two by the ENABLE bit. IER, CFGR and
 * CFGR2 "must only be modified when the LPTIM is disabled" (26.7.3, 26.7.4,
 * 26.7.9): that is the lock `disabled` below. CMP and ARR "must only be
 * modified when the LPTIM is enabled" (26.7.6, 26.7.7) and the four other
 * bits of CR "can be set only when the LPTIM is enabled" (26.7.5): a Lock
 * has no word for that opposite rule, so `needs_enable` names the registers
 * it holds for, and the host's model judges it.
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include "util/register.hpp"

namespace brio {

struct LptimV1bRegs {
    static constexpr Lock disabled{"ENABLE", 0x10, 1u << 0};

    /// Interrupt and status register (26.7.1).
    struct Isr {
        static constexpr Field cmpm{"CMPM", 0, 1, Access::r};         ///< CNT reached CMP
        static constexpr Field arrm{"ARRM", 1, 1, Access::r};         ///< CNT reached ARR
        static constexpr Field exttrig{"EXTTRIG", 2, 1, Access::r};   ///< a valid external trigger edge
        static constexpr Field cmpok{"CMPOK", 3, 1, Access::r};       ///< the last write to CMP has landed
        static constexpr Field arrok{"ARROK", 4, 1, Access::r};       ///< the last write to ARR has landed
        static constexpr Field up{"UP", 5, 1, Access::r};             ///< encoder: the direction became up
        static constexpr Field down{"DOWN", 6, 1, Access::r};         ///< encoder: the direction became down
        static constexpr Field fields[]{cmpm, arrm, exttrig, cmpok, arrok, up, down};
        static constexpr Register reg{"ISR", 0x00, 0x0000, fields};
    };

    /// Interrupt clear register (26.7.2): writing 1 clears the flag of the
    /// same position in ISR.
    struct Icr {
        static constexpr Field cmpmcf{"CMPMCF", 0, 1, Access::w};
        static constexpr Field arrmcf{"ARRMCF", 1, 1, Access::w};
        static constexpr Field exttrigcf{"EXTTRIGCF", 2, 1, Access::w};
        static constexpr Field cmpokcf{"CMPOKCF", 3, 1, Access::w};
        static constexpr Field arrokcf{"ARROKCF", 4, 1, Access::w};
        static constexpr Field upcf{"UPCF", 5, 1, Access::w};
        static constexpr Field downcf{"DOWNCF", 6, 1, Access::w};
        static constexpr Field fields[]{cmpmcf, arrmcf, exttrigcf, cmpokcf, arrokcf, upcf, downcf};
        static constexpr Register reg{"ICR", 0x04, 0x0000, fields};
    };

    /// Interrupt enable register (26.7.3), at the flags' own positions.
    struct Ier {
        static constexpr Field cmpmie{"CMPMIE", 0, 1, disabled};
        static constexpr Field arrmie{"ARRMIE", 1, 1, disabled};
        static constexpr Field exttrigie{"EXTTRIGIE", 2, 1, disabled};
        static constexpr Field cmpokie{"CMPOKIE", 3, 1, disabled};
        static constexpr Field arrokie{"ARROKIE", 4, 1, disabled};
        static constexpr Field upie{"UPIE", 5, 1, disabled};
        static constexpr Field downie{"DOWNIE", 6, 1, disabled};
        static constexpr Field fields[]{cmpmie, arrmie, exttrigie, cmpokie, arrokie, upie, downie};
        static constexpr Register reg{"IER", 0x08, 0x0000, fields};
    };

    /// Configuration register (26.7.4).
    struct Cfgr {
        static constexpr Field cksel{"CKSEL", 0, 1, disabled};           ///< 0 = the kernel clock, 1 = Input1
        static constexpr Field ckpol{"CKPOL", 1, 2, disabled};           ///< the edge, or the encoder's sub-mode
        static constexpr Field ckflt{"CKFLT", 3, 2, disabled};
        static constexpr Field trgflt{"TRGFLT", 6, 2, disabled};
        static constexpr Field presc{"PRESC", 9, 3, disabled};           ///< the clock / 2^PRESC
        static constexpr Field trigsel{"TRIGSEL", 13, 3, disabled};
        static constexpr Field trigen{"TRIGEN", 17, 2, disabled};
        static constexpr Field timout{"TIMOUT", 19, 1, disabled};
        static constexpr Field wave{"WAVE", 20, 1, disabled};
        static constexpr Field wavpol{"WAVPOL", 21, 1, disabled};
        static constexpr Field preload{"PRELOAD", 22, 1, disabled};
        static constexpr Field countmode{"COUNTMODE", 23, 1, disabled};
        static constexpr Field enc{"ENC", 24, 1, disabled};
        static constexpr Field fields[]{cksel,  ckpol, ckflt, trgflt, presc,   trigsel,   trigen,
                                        timout, wave,  wavpol, preload, countmode, enc};
        static constexpr Register reg{"CFGR", 0x0C, 0x0000, fields};
    };

    /// Control register (26.7.5). The two start bits and COUNTRST are set by
    /// software and cleared by the hardware.
    struct Cr {
        static constexpr Field enable{"ENABLE", 0};
        static constexpr Field sngstrt{"SNGSTRT", 1, 1, Access::rs};
        static constexpr Field cntstrt{"CNTSTRT", 2, 1, Access::rs};
        static constexpr Field countrst{"COUNTRST", 3, 1, Access::rs};
        static constexpr Field rstare{"RSTARE", 4};
        static constexpr Field fields[]{enable, sngstrt, cntstrt, countrst, rstare};
        static constexpr Register reg{"CR", 0x10, 0x0000, fields};
    };

    /// Compare register (26.7.6).
    struct Cmp {
        static constexpr Field cmp{"CMP", 0, 16};
        static constexpr Field fields[]{cmp};
        static constexpr Register reg{"CMP", 0x14, 0x0000, fields};
    };

    /// Autoreload register (26.7.7): "strictly greater than" CMP.
    struct Arr {
        static constexpr Field arr{"ARR", 0, 16};
        static constexpr Field fields[]{arr};
        static constexpr Register reg{"ARR", 0x18, 0x0001, fields};
    };

    /// Counter register (26.7.8): on a kernel clock asynchronous to the bus
    /// a value is reliable once two consecutive reads agree.
    struct Cnt {
        static constexpr Field cnt{"CNT", 0, 16, Access::r};
        static constexpr Field fields[]{cnt};
        static constexpr Register reg{"CNT", 0x1C, 0x0000, fields};
    };

    /// Configuration register 2 (26.7.9): what each input is connected to.
    struct Cfgr2 {
        static constexpr Field in1sel{"IN1SEL", 0, 2, disabled};
        static constexpr Field in2sel{"IN2SEL", 4, 2, disabled};
        static constexpr Field fields[]{in1sel, in2sel};
        static constexpr Register reg{"CFGR2", 0x24, 0x0000, fields};
    };

    /// The registers written only while ENABLE stands.
    static constexpr uint16_t needs_enable[]{Cmp::reg.offset, Arr::reg.offset};

    static constexpr Register registers[]{Isr::reg, Icr::reg, Ier::reg, Cfgr::reg, Cr::reg,
                                          Cmp::reg, Arr::reg, Cnt::reg, Cfgr2::reg};
    static constexpr RegisterBlock block{"lptim_v1b", 0x28, registers};

    /// The block's map: `Word` is a memory-mapped register on a chip and a
    /// model's word on the host.
    template <typename Word>
    struct Block {
        Word ISR;
        Word ICR;
        Word IER;
        Word CFGR;
        Word CR;
        Word CMP;
        Word ARR;
        Word CNT;
        Word reserved;
        Word CFGR2;
    };
};

static_assert(well_formed(LptimV1bRegs::block));
static_assert(LptimV1bRegs::disabled.mask == LptimV1bRegs::Cr::enable &&
              LptimV1bRegs::disabled.offset == LptimV1bRegs::Cr::reg.offset);
static_assert(offsetof(LptimV1bRegs::Block<MmioWord>, CR) == LptimV1bRegs::Cr::reg.offset &&
              offsetof(LptimV1bRegs::Block<MmioWord>, CNT) == LptimV1bRegs::Cnt::reg.offset &&
              offsetof(LptimV1bRegs::Block<MmioWord>, CFGR2) == LptimV1bRegs::Cfgr2::reg.offset &&
              sizeof(LptimV1bRegs::Block<MmioWord>) == LptimV1bRegs::block.size,
              "the map and the description put a register at one offset");

} // namespace brio
