/*
 * vrefbuf_v2a2.hpp
 *
 * The registers of ST's voltage reference buffer, version 2a2: the STM32H5's
 * (RM0481 Rev 5 section 31.5). The scale, VRS, has three bits, 6:4; every other field is the
 * one brio/st/regs/vrefbuf_v1.hpp describes.
 */

#pragma once

#include "st/regs/vrefbuf_v1.hpp"

namespace brio {

struct VrefbufV2a2Regs : VrefbufV1RegsOf<4, 3> {
    static constexpr RegisterBlock block{"vrefbuf_v2a2", 0x08, registers};
};

static_assert(well_formed(VrefbufV2a2Regs::block));

} // namespace brio
