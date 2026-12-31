/*
 * lptim_v1b_g4.hpp
 *
 * The registers of ST's low-power timer, version 1b, as the STM32G4 carries
 * it. The counter, its flags and its control are the STM32G0's
 * (brio/st/regs/lptim_v1b.hpp): RM0440 Rev 9 sections 33.7.1 to 33.7.8
 * describe the same bits. Two things differ:
 *
 *  - TRIGSEL has a fourth bit, away from the other three: bit 29 of CFGR
 *    (33.7.4);
 *  - the inputs are selected in an option register, OR at 0x20 (33.7.9), and
 *    there is no CFGR2. The manual states no rule of ENABLE for OR.
 *
 * One driver covers both maps (brio/st/lptim_v1b.hpp).
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include "st/regs/lptim_v1b.hpp"
#include "util/register.hpp"

namespace brio {

struct LptimV1bG4Regs {
    static constexpr Lock disabled = LptimV1bRegs::disabled;

    using Isr = LptimV1bRegs::Isr;     // 33.7.1
    using Icr = LptimV1bRegs::Icr;     // 33.7.2
    using Ier = LptimV1bRegs::Ier;     // 33.7.3
    using Cr = LptimV1bRegs::Cr;       // 33.7.5
    using Cmp = LptimV1bRegs::Cmp;     // 33.7.6
    using Arr = LptimV1bRegs::Arr;     // 33.7.7
    using Cnt = LptimV1bRegs::Cnt;     // 33.7.8

    /// Configuration register (33.7.4).
    struct Cfgr {
        using Common = LptimV1bRegs::Cfgr;
        static constexpr Field cksel = Common::cksel;
        static constexpr Field ckpol = Common::ckpol;
        static constexpr Field ckflt = Common::ckflt;
        static constexpr Field trgflt = Common::trgflt;
        static constexpr Field presc = Common::presc;
        static constexpr Field trigsel = Common::trigsel;                ///< TRIGSEL[2:0]
        static constexpr Field trigen = Common::trigen;
        static constexpr Field timout = Common::timout;
        static constexpr Field wave = Common::wave;
        static constexpr Field wavpol = Common::wavpol;
        static constexpr Field preload = Common::preload;
        static constexpr Field countmode = Common::countmode;
        static constexpr Field enc = Common::enc;
        static constexpr Field trigsel_3{"TRIGSEL_3", 29, 1, LptimV1bRegs::disabled};
        static constexpr Field fields[]{cksel,  ckpol, ckflt,  trgflt,  presc,     trigsel, trigen,
                                        timout, wave,  wavpol, preload, countmode, enc,     trigsel_3};
        static constexpr Register reg{"CFGR", 0x0C, 0x0000, fields};
    };

    /// Option register (33.7.9): bit 0 of each input's field takes it from
    /// the pad (0) or from a comparator (1), the two above say which one.
    struct Or {
        static constexpr Field in1_0{"IN1_0", 0};
        static constexpr Field in2_0{"IN2_0", 1};
        static constexpr Field in1_2_1{"IN1_2_1", 2, 2};
        static constexpr Field in2_2_1{"IN2_2_1", 4, 2};
        static constexpr Field fields[]{in1_0, in2_0, in1_2_1, in2_2_1};
        static constexpr Register reg{"OR", 0x20, 0x0000, fields};
    };

    /// The registers written only while ENABLE stands (33.7.6, 33.7.7).
    static constexpr uint16_t needs_enable[]{Cmp::reg.offset, Arr::reg.offset};

    static constexpr Register registers[]{Isr::reg, Icr::reg, Ier::reg, Cfgr::reg, Cr::reg,
                                          Cmp::reg, Arr::reg, Cnt::reg, Or::reg};
    static constexpr RegisterBlock block{"lptim_v1b_g4", 0x24, registers};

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
        Word OR;
    };
};

static_assert(well_formed(LptimV1bG4Regs::block));
static_assert(offsetof(LptimV1bG4Regs::Block<MmioWord>, CNT) == LptimV1bG4Regs::Cnt::reg.offset &&
              offsetof(LptimV1bG4Regs::Block<MmioWord>, OR) == LptimV1bG4Regs::Or::reg.offset &&
              sizeof(LptimV1bG4Regs::Block<MmioWord>) == LptimV1bG4Regs::block.size,
              "the map and the description put a register at one offset");

} // namespace brio
