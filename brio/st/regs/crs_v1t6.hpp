/*
 * crs_v1t6.hpp
 *
 * The registers of ST's clock recovery system, version 1, with a TRIM of six
 * bits: the STM32H5's (RM0481 Rev 5 section 12.7). Every other field is the
 * one brio/st/regs/crs_v1.hpp describes.
 */

#pragma once

#include "st/regs/crs_v1.hpp"

namespace brio {

struct CrsV1t6Regs : CrsV1RegsOf<6> {
    static constexpr RegisterBlock block{"crs_v1t6", 0x10, registers};
};

static_assert(well_formed(CrsV1t6Regs::block));

} // namespace brio
