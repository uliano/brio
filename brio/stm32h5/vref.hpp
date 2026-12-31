/*
 * vref.hpp
 *
 * The STM32H5's analog reference: VREF+, the rail the ADCs and the DAC
 * measure against, and VREFBUF (RM0481 ch. 31), the on-chip buffer that
 * can drive it at 2.5, 2.048 or 1.8 V. A program choosing what its
 * converters measure against takes `Ref` and `ref_mv()` from here - the
 * reference vocabulary util/analog.hpp leaves to each target under the
 * same name - and `Vref`, the buffer, a monostate (static members only).
 *
 * The smallest use leaves the buffer as reset left it (off, VREF+ an
 * input) and measures the rail: the reference is `Ref::external`, and
 * stm32h5/adc.hpp's vdda_mv() gives its value through VREFINT and the
 * factory's measurement. That is the only use on both bench boards
 * (below).
 *
 * The buffer is version 2a2 of ST's design, and its driver is
 * brio/st/vrefbuf_v1.hpp: read its opening comment for who may call what and
 * for the rule that shapes it - on a board that ties VREF+ to VDDA the buffer
 * must never drive the pin, so enable() and hold() take the board's word as a
 * template argument, `Vref::enable<board::vref_plus>(...)`, and refuse at
 * compile time. This file states what the STM32H5 decides around the block:
 *
 *  - three levels, 2.5, 2.048 and 1.8 V;
 *  - a clock gate of its own, RCC_APB3ENR.VREFEN;
 *  - the packages that bond VREF+ to VDDA themselves, where the buffer "is not
 *    available and must be kept disabled" (DS14258 3.10.1): the STM32H562's
 *    LQFP64 and the STM32H523's LQFP48 (stm32h5/device_tables.hpp's
 *    vref_plus_pad). A board can do the same on a package that does not - the
 *    bench's 100-pin board feeds VREF+ from VDDA through 47 Ohm - and its board
 *    file says so.
 *
 * Errata: ES0565 Rev 9's 2.8.1 (the pull-down on VREFBUF's output missing,
 * so the VREF+ capacitor discharges slowly after the buffer is switched
 * off) is revision A's alone; the bench parts are revision X.
 */

#pragma once

#include <stdint.h>

#include "stm32h5xx.h"

#include "st/regs/vrefbuf_v2a2.hpp"
#include "st/vrefbuf_v1.hpp"
#include "stm32h5/chip.hpp"
#include "stm32h5/clock.hpp"
#include "stm32h5/device_tables.hpp"

namespace brio {

// =============================================================================
// The reference vocabulary (util/analog.hpp's `Ref` for this target)
// =============================================================================

/// What VREF+ is worth, as far as software can know it: `external` (the
/// reset arrangement, and the only one where the board ties VREF+ to VDDA)
/// - the board's rail, which the chip does not know, so ref_mv() wants the
/// number and stm32h5/adc.hpp's vdda_mv() measures it - or one of
/// VREFBUF's three levels (table 314).
enum class Ref : uint8_t {
    external = 0,
    buffer_2v5 = 1,     ///< VREFBUF0, VRS = 000
    buffer_2v048 = 2,   ///< VREFBUF1, VRS = 001
    buffer_1v8 = 3,     ///< VREFBUF2, VRS = 010
};

/// The reference in millivolts: the buffer levels' nominal values (DS14258
/// table 108 gives 2.500, 2.049 and 1.804 V typical at 30 C), `known_mv`
/// for `external`. Zero means "not known".
constexpr uint16_t ref_mv(Ref r, uint16_t known_mv = 0) {
    switch (r) {
        case Ref::buffer_2v5: return 2500;
        case Ref::buffer_2v048: return 2048;
        case Ref::buffer_1v8: return 1800;
        default: return known_mv;
    }
}

// =============================================================================
// VREFBUF (RM0481 ch. 31)
// =============================================================================
//
// The register-facing half is compiled only where the device header
// declares the block: the H503 has no VREFBUF, no VREFBUF_TypeDef and none
// of its bit names, and a Vref spelled there is a compile error naming the
// type. The vocabulary above - Ref, ref_mv() - and the driver's VrefPlus are
// every part's.

#if defined(VREFBUF_BASE)

/// VREFBUF_CSR.VRS (31.5.1).
enum class VrefScale : uint8_t { v2_5 = 0, v2_048 = 1, v1_8 = 2 };

/// The STM32H5's block (VrefbufV1Chip).
struct Stm32h5Vrefbuf : Stm32h5Chip {
    using Regs = VrefbufV2a2Regs;
    [[gnu::always_inline]] static Regs::Block<Word>& regs() { return block_at<Regs::Block<Word>>(VREFBUF_BASE); }

    /// RCC_APB3ENR.VREFEN (11.8.32), the block's alone.
    static void bus_clock(bool on) { Rcc::apb3_clock(RCC_APB3ENR_VREFEN, on); }
    static bool bus_clock() { return Rcc::apb3_clock(RCC_APB3ENR_VREFEN); }

    using Scale = VrefScale;
    static constexpr uint8_t scales = 3;
    using Reference = Ref;
    static constexpr bool pin = vref_plus_pad;
    static constexpr uint32_t ready_spins = 0x40'0000u;
};

static_assert(VrefbufV1Chip<Stm32h5Vrefbuf>);
static_assert(static_cast<uint8_t>(Ref::buffer_2v5) == static_cast<uint8_t>(VrefScale::v2_5) + 1u &&
              static_cast<uint8_t>(Ref::buffer_2v048) == static_cast<uint8_t>(VrefScale::v2_048) + 1u &&
              static_cast<uint8_t>(Ref::buffer_1v8) == static_cast<uint8_t>(VrefScale::v1_8) + 1u);

/// The buffer. A class template over the reserve's verdict, so the refusal
/// on a part whose chapter was not read (the H5Ex/H5Fx) fires where `Vref`
/// is used; `Vref` below is the name programs write.
template <bool known = analog_known>
class VrefOn : public VrefbufV1<Stm32h5Vrefbuf> {
    static_assert(known, "brio Vref: this part's VREFBUF chapter is not RM0481's - not read, so refused");
};

using Vref = VrefOn<>;

#endif // VREFBUF_BASE

} // namespace brio
