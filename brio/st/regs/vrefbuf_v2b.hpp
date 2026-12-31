/*
 * vrefbuf_v2b.hpp
 *
 * The registers of ST's voltage reference buffer, version 2b: the STM32G4's
 * (RM0440 Rev 9 section 23.4). The scale, VRS, has two bits, 5:4; every other field is the
 * one brio/st/regs/vrefbuf_v1.hpp describes.
 */

#pragma once

#include "st/regs/vrefbuf_v1.hpp"

namespace brio {

struct VrefbufV2bRegs : VrefbufV1RegsOf<4, 2> {
    static constexpr RegisterBlock block{"vrefbuf_v2b", 0x08, registers};
};

static_assert(well_formed(VrefbufV2bRegs::block));

} // namespace brio
