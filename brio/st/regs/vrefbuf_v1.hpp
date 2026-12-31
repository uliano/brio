/*
 * vrefbuf_v1.hpp
 *
 * The registers of ST's voltage reference buffer, version 1: the amplifier
 * that can drive the VREF+ pin. Three chips' manuals describe two registers
 * that agree but for one field, VRS, the scale:
 *
 *   VrefbufV1Regs     bit 2, one bit: the STM32G0 (RM0444 Rev 6 section 17.3)
 *   VrefbufV2bRegs    bits 5:4: the STM32G4 (RM0440 Rev 9 section 23.4),
 *                     brio/st/regs/vrefbuf_v2b.hpp
 *   VrefbufV2a2Regs   bits 6:4: the STM32H5 (RM0481 Rev 5 section 31.5),
 *                     brio/st/regs/vrefbuf_v2a2.hpp
 *
 * so the description is a template over where VRS stands and how wide it is,
 * and one driver (brio/st/vrefbuf_v1.hpp), one model
 * (brio/host/sim_vrefbuf_v1.hpp) and one suite are written against the three.
 * It is in the words of util/register.hpp.
 *
 * What no field says: TRIM is loaded with the factory's value at reset, so
 * CCR has no reset value of its own (it is given as 0 here); on the STM32G4
 * and the STM32H5 a change of VRS loads it again, until software writes it.
 * Those two manuals let VRS be written with the buffer disabled alone; the
 * STM32G0's says nothing about it.
 */

#pragma once

#include <stddef.h>

#include "util/register.hpp"

namespace brio {

template <uint8_t vrs_pos, uint8_t vrs_bits>
struct VrefbufV1RegsOf {
    static constexpr Lock enabled{"ENVR", 0x00, 1u << 0};

    /// Control and status register (17.3.1).
    struct Csr {
        static constexpr Field envr{"ENVR", 0};                 ///< the reference on
        static constexpr Field hiz{"HIZ", 1};                   ///< 1 = the pin not connected to the buffer
        static constexpr Field vrs{"VRS", vrs_pos, vrs_bits, Access::rw, vrs_bits > 1 ? &enabled : nullptr};   ///< the scale
        static constexpr Field vrr{"VRR", 3, 1, Access::r};     ///< the output is at its level
        static constexpr Field fields[]{envr, hiz, vrs, vrr};
        static constexpr Register reg{"CSR", 0x00, 0x0000'0002, fields};
    };

    /// Calibration control register (17.3.2).
    struct Ccr {
        static constexpr Field trim{"TRIM", 0, 6};
        static constexpr Field fields[]{trim};
        static constexpr Register reg{"CCR", 0x04, 0x0000'0000, fields};
    };

    static constexpr Register registers[]{Csr::reg, Ccr::reg};

    /// The block's map: `Word` is a memory-mapped register on a chip and a
    /// model's word on the host.
    template <typename Word>
    struct Block {
        Word CSR;
        Word CCR;
    };
};

struct VrefbufV1Regs : VrefbufV1RegsOf<2, 1> {
    static constexpr RegisterBlock block{"vrefbuf_v1", 0x08, registers};
};

static_assert(well_formed(VrefbufV1Regs::block));
static_assert(offsetof(VrefbufV1Regs::Block<MmioWord>, CCR) == VrefbufV1Regs::Ccr::reg.offset &&
              sizeof(VrefbufV1Regs::Block<MmioWord>) == VrefbufV1Regs::block.size,
              "the map and the description put a register at one offset");

} // namespace brio
