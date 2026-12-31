/*
 * vref.hpp
 *
 * The STM32G0's analog reference: the VREF+ rail every converter of this
 * family measures against, and the on-chip buffer that can drive it
 * (VREFBUF, RM0444 ch. 17). A program choosing what its ADC, DAC or
 * comparator measures against takes two things from here: `Ref` and
 * `ref_mv()`, the reference vocabulary util/analog.hpp leaves to each
 * target under the same name, and `Vref`, the buffer, a monostate
 * (static members only, nothing to instantiate).
 *
 * The smallest use leaves the buffer off and measures the rail instead:
 * the reference is `Ref::external`, and stm32g0/adc.hpp's `vdda_mv()`
 * gives its value in millivolts through VREFINT and its factory value.
 * A board whose VREF+ pin is free can instead run
 *
 *   brio::Vref::init();                 // the SYSCFG gate
 *   brio::Vref::enable({.scale = brio::VrefScale::v2_048,
 *                       .board_vref_pin_is_free = true});
 *
 * and measure against `Ref::buffer_2v048`.
 *
 * The buffer is version 1 of ST's design, and its driver is
 * brio/st/vrefbuf_v1.hpp: read its opening comment for who may call what and
 * for the rule that shapes it - on a board that ties VREF+ to VDDA the buffer
 * must never drive the pin, and nothing inside the chip can tell. This
 * family's enable() takes the board's word in its configuration, by name, and
 * refuses while it is false; hold() takes no word and refuses unless enable()
 * left the buffer on, because on a package that bonds VREF+ to VDDA the buffer
 * "must be kept disabled" (17.1), and hold mode keeps ENVR set.
 *
 * Why this file exists at all, and why `brio::Ref` lives here rather
 * than in stm32g0/adc.hpp: on this family there is one shared reference
 * block. The ADC (15.3.1), the DAC (16.4.6) and the comparators' VREFINT
 * scaler all work against the same VREF+ pin, and the buffer of chapter
 * 17 is the one thing that can change what that pin is worth. One enum
 * therefore serves all three converters, and it sits in the chapter
 * that owns the rail. util/analog.hpp's contract is the usual one: `Ref`
 * and `ref_mv()` are each target's, under the same name.
 *
 * The family's facts:
 *
 *  - Two levels, 2.048 and 2.5 V.
 *  - The block is behind SYSCFG's clock gate, RCC_APBENR2.SYSCFGEN, which
 *    chapter 17 names nowhere: VREFBUF_BASE is SYSCFG_BASE + 0x30, the same
 *    block the comparators live in. With the gate closed VREFBUF_CSR reads
 *    zero, which is not its reset value; init() opens it.
 *  - The LQFP64 gives VREF+ a pin of its own (DS13560 table 12, pin 7), and a
 *    board may still tie it to VDDA.
 *
 * Errata: ES0548 Rev 3 has no item touching VREFBUF on either silicon
 * revision.
 */

#pragma once

#include <stdint.h>

#include "stm32g0xx.h"

#include "st/vrefbuf_v1.hpp"
#include "stm32g0/chip.hpp"
#include "stm32g0/clock.hpp"
#include "stm32g0/device_tables.hpp"

namespace brio {

// =============================================================================
// The reference vocabulary (util/analog.hpp's `Ref` for this target)
// =============================================================================

/// What VREF+ is worth, as far as software can know it.
///
/// `external` is the reset arrangement and the one every board that ties
/// VREF+ to VDDA is stuck with: the chip does not know the number, so
/// `ref_mv()` wants it - and stm32g0/adc.hpp's `vdda_mv()` is how it is
/// measured rather than assumed, through VREFINT and its factory value.
enum class Ref : uint8_t {
    external = 0,      ///< VREF+ as the board supplies it (VDDA, or a source)
    buffer_2v048 = 1,  ///< VREFBUF driving VREF+, VRS = 0 (17.2)
    buffer_2v5 = 2,    ///< VREFBUF driving VREF+, VRS = 1
};

/// The buffer codes are valid only where there is a buffer: the value
/// line (G0x0) has no VREFBUF at all, and its VREF+ is whatever the
/// board supplies.
constexpr bool ref_valid(Ref r) {
    if (r == Ref::external) {
        return true;
    }
    return vrefbuf_present() && (r == Ref::buffer_2v048 || r == Ref::buffer_2v5);
}

/// The reference in millivolts. For the two buffer levels these are
/// 17.2's nominal values (DS13560 table 67 gives their tolerance); for
/// `external` the answer is `known_mv`, which a caller gets from
/// `Adc::vdda_mv()` or from its own board knowledge. A zero answer means
/// "not known", and every arithmetic verb above treats it as such rather
/// than dividing by it.
constexpr uint16_t ref_mv(Ref r, uint16_t known_mv = 0) {
    switch (r) {
        case Ref::buffer_2v048: return 2048;
        case Ref::buffer_2v5: return 2500;
        case Ref::external:
        default: return known_mv;
    }
}

// =============================================================================
// VREFBUF (RM0444 ch. 17)
// =============================================================================
//
// The register-facing half is compiled only where the device header
// declares the block (stm32g0/fdcan.hpp has the same shape): the x0
// value line has no
// VREFBUF, no VREFBUF_TypeDef and none of the CSR bit names, and a Vref
// spelled there is a compile error naming the reason rather than a
// monostate over an address that does not exist. The vocabulary above
// - Ref, ref_valid(), ref_mv() - is every part's.

#if defined(VREFBUF_BASE)

/// VREFBUF_CSR.VRS - which of the two levels the buffer produces.
enum class VrefScale : uint8_t { v2_048 = 0, v2_5 = 1 };

/// What `Vref::enable()` is asked for.
///
/// `board_vref_pin_is_free` is not a convenience flag: it is the caller
/// asserting the one fact 17.1 needs and no register carries - that
/// nothing on the board drives VREF+. Leaving it false is what makes
/// every enable a refusal, which is the safe default for a driver that
/// cannot see the schematic.
struct VrefBufConfig {
    VrefScale scale = VrefScale::v2_048;
    bool board_vref_pin_is_free = false;
};

/// The STM32G0's block (VrefbufV1Chip).
struct Stm32g0Vrefbuf : Stm32g0Chip {
    using Regs = VrefbufV1Regs;
    [[gnu::always_inline]] static Regs::Block<Word>& regs() { return block_at<Regs::Block<Word>>(VREFBUF_BASE); }

    /// RCC_APBENR2.SYSCFGEN (5.4.16), shared with SYSCFG and the comparators.
    static void bus_clock(bool on) { Rcc::apb2_clock(RCC_APBENR2_SYSCFGEN, on); }
    static bool bus_clock() { return Rcc::apb2_clock(RCC_APBENR2_SYSCFGEN); }

    using Scale = VrefScale;
    static constexpr uint8_t scales = 2;
    using Reference = Ref;
    /// Not tabulated by package: the board answers for its own.
    static constexpr bool pin = true;
    static constexpr uint32_t ready_spins = 0xFFFFu;
};

static_assert(VrefbufV1Chip<Stm32g0Vrefbuf>);
static_assert(static_cast<uint8_t>(Ref::buffer_2v048) == static_cast<uint8_t>(VrefScale::v2_048) + 1u &&
              static_cast<uint8_t>(Ref::buffer_2v5) == static_cast<uint8_t>(VrefScale::v2_5) + 1u);

/// The buffer: the version's driver, enable() and hold() in this family's
/// form.
struct Vref : VrefbufV1<Stm32g0Vrefbuf> {
    /// Drive VREF+ at `cfg.scale` and wait for it, at most `spins` reads. False
    /// with nothing written when the configuration does not say that the
    /// board leaves the pin free, or while the buffer is on at another
    /// level; false too if the output never gets there, disable() then.
    static bool enable(const VrefBufConfig& cfg, uint32_t spins = Stm32g0Vrefbuf::ready_spins) {
        return cfg.board_vref_pin_is_free && drive(cfg.scale, spins);
    }

    /// Hold: the reference on, the pin released, its voltage kept by the
    /// external capacitor that enable() charged. False, nothing written, unless
    /// enable() left the buffer on.
    static bool hold() { return let_go_if_on(); }

    /// The same as disable(): the reset arrangement is the released one.
    static void release() { disable(); }
};

#endif // VREFBUF_BASE

} // namespace brio
