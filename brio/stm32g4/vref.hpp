/*
 * vref.hpp (stm32g4)
 *
 * The STM32G4's analog reference: VREF+, the rail the ADCs and the DACs measure
 * against, and VREFBUF (RM0440 ch. 23), the on-chip buffer that can drive it at
 * 2.048, 2.5 or 2.9 V. A program choosing what its converters measure against
 * takes `Ref` and `ref_mv()` from here - the reference vocabulary
 * util/analog.hpp leaves to each target under the same name - and `Vref`, the
 * buffer.
 *
 * The buffer is version 2b of ST's design, and its driver is
 * brio/st/vrefbuf_v1.hpp: read its opening comment for the smallest use, for
 * who may call what and for the rule that shapes it - on a board that ties
 * VREF+ to VDDA the buffer must never drive the pin, so enable() and hold()
 * take the board's word as a template argument and refuse at compile time. This
 * file states what the STM32G4 decides around the block:
 *
 *  - three levels, 2.048, 2.5 and 2.9 V;
 *  - SYSCFG's clock gate, RCC_APB2ENR.SYSCFGEN, "SYSCFG + COMP + VREFBUF +
 *    OPAMP clock enable" (7.4.19), which nothing here closes;
 *  - VREF+ "is double-bonded with VDDA on some packages" (DS12288 3.20), which
 *    are not tabulated here: the board answers for its own.
 *
 * The parts whose header declares no VREFBUF_BASE (the G411, the G414 and the
 * GBK1CB) have the vocabulary and no Vref.
 */

#pragma once

#include <stdint.h>

#include "stm32g4xx.h"

#include "st/regs/vrefbuf_v2b.hpp"
#include "st/vrefbuf_v1.hpp"
#include "stm32g4/chip.hpp"
#include "stm32g4/clock.hpp"

namespace brio {

/// What VREF+ is worth, as far as software can know it: the board's rail,
/// whose voltage the chip does not know, or one of the buffer's levels.
enum class Ref : uint8_t {
    external = 0,
    buffer_2v048 = 1,   ///< VRS = 00
    buffer_2v5 = 2,     ///< VRS = 01
    buffer_2v9 = 3,     ///< VRS = 10
};

/// The reference in millivolts: the levels' nominal values (23.2),
/// `known_mv` for `external`. Zero means "not known".
constexpr uint16_t ref_mv(Ref r, uint16_t known_mv = 0) {
    switch (r) {
        case Ref::buffer_2v048: return 2048;
        case Ref::buffer_2v5: return 2500;
        case Ref::buffer_2v9: return 2900;
        default: return known_mv;
    }
}

#if defined(VREFBUF_BASE)

/// VREFBUF_CSR.VRS (23.4.1).
enum class VrefScale : uint8_t { v2_048 = 0, v2_5 = 1, v2_9 = 2 };

/// The STM32G4's block (VrefbufV1Chip).
struct Stm32g4Vrefbuf : Stm32g4Chip {
    using Regs = VrefbufV2bRegs;
    [[gnu::always_inline]] static Regs::Block<Word>& regs() { return block_at<Regs::Block<Word>>(VREFBUF_BASE); }

    static void bus_clock(bool on) { Rcc::apb2_clock(RCC_APB2ENR_SYSCFGEN, on); }
    static bool bus_clock() { return Rcc::apb2_clock(RCC_APB2ENR_SYSCFGEN); }

    using Scale = VrefScale;
    static constexpr uint8_t scales = 3;
    using Reference = Ref;
    static constexpr bool pin = true;
    static constexpr uint32_t ready_spins = 0x40'0000u;
};

static_assert(VrefbufV1Chip<Stm32g4Vrefbuf>);
static_assert(static_cast<uint8_t>(Ref::buffer_2v048) == static_cast<uint8_t>(VrefScale::v2_048) + 1u &&
              static_cast<uint8_t>(Ref::buffer_2v5) == static_cast<uint8_t>(VrefScale::v2_5) + 1u &&
              static_cast<uint8_t>(Ref::buffer_2v9) == static_cast<uint8_t>(VrefScale::v2_9) + 1u);

using Vref = VrefbufV1<Stm32g4Vrefbuf>;

#endif // VREFBUF_BASE

} // namespace brio
