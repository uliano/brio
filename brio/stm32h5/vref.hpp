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
 * Which context may call what. Everything here is a setup verb: init()
 * and the readbacks are one access each, select_scale(), hold() and
 * disable() one read-modify-write of VREFBUF_CSR, enable() the same and a
 * bounded poll
 * for VRR with interrupts on - from main() or an active object's handler
 * (an active object is a brio task the kernel serves one event at a
 * time), not from an interrupt handler. Nothing masks interrupts and
 * nothing keeps storage.
 *
 * THE RULE THAT SHAPES THE DRIVER. Table 315 has four modes, and two of
 * them DRIVE THE VREF+ PAD: ENVR = 1, HIZ = 0 connects the buffer's output
 * to it, and ENVR = 0, HIZ = 0 - "VREFBUF buffer off mode" - pulls it down
 * to VSSA. On a board that ties VREF+ to VDDA either is a fight with the
 * supply. Where the package bonds VREF+ to VDDA itself (the LQFP64:
 * DS14258 figure 5's pin 13, VDDA/VREF+) "the internal voltage reference
 * buffer is not available and must be kept disabled" (DS14258 3.10.1;
 * 3.27 and the pinout table's note 2 say the same), and a board can do the
 * same on the LQFP100 - the bench's 100-pin board feeds VREF+ from VDDA
 * through 47 Ohm. Nothing inside the chip can tell: a VREF+ bonded to VDDA
 * and a free VREF+ fed 3.3 V look the same to software. So every verb that
 * turns the buffer on - enable() and hold() - takes the board's word as a
 * template argument (`Vref::enable<board::vref_plus>(...)`, the board file
 * stating `VrefPlus::tied_to_vdda` or `VrefPlus::free`) and refuses at
 * compile time on `tied_to_vdda` and on a package without the pad; the
 * pull-down mode has no verb at all. select_scale() needs no word: it
 * changes the level and its trim with the buffer off and drives nothing.
 * The reset state (ENVR = 0, HIZ = 1, "external voltage reference mode")
 * is safe, and disable() always returns to it, never to the pull-down.
 *
 * The block sits on APB3 behind RCC_APB3ENR.VREFEN; with the gate closed
 * VREFBUF_CSR reads 0 - table 315's pull-down mode, which it is not - so
 * init() opens the gate and every readback assumes it.
 *
 * Errata: ES0565 Rev 9's 2.8.1 (the pull-down on VREFBUF's output missing,
 * so the VREF+ capacitor discharges slowly after the buffer is switched
 * off) is revision A's alone; the bench parts are revision X.
 */

#pragma once

#include <stdint.h>

#include "stm32h5xx.h"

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

/// The board's word on its VREF+ pad, stated in the board file
/// (boards/<type>/board.hpp's `vref_plus`): tied to VDDA (a package bond, a
/// strap, a resistor) or free for the buffer to drive.
enum class VrefPlus : uint8_t { tied_to_vdda = 0, free = 1 };

// =============================================================================
// VREFBUF (RM0481 ch. 31)
// =============================================================================

//
// The register-facing half is compiled only where the device header
// declares the block: the H503 has no VREFBUF, no VREFBUF_TypeDef and none
// of its bit names, and a Vref spelled there is a compile error naming the
// type. The vocabulary above - Ref, ref_mv(), VrefPlus - is every part's.

#if defined(VREFBUF_BASE)

/// VREFBUF_CSR.VRS (31.5.1).
enum class VrefScale : uint8_t { v2_5 = 0, v2_048 = 1, v1_8 = 2 };

/// The buffer. A class template over the reserve's verdict, so the refusal
/// on a part whose chapter was not read (the H5Ex/H5Fx) fires where `Vref`
/// is used; `Vref` below is the name programs write.
template <bool known = analog_known>
class VrefOn {
    static_assert(known, "brio Vref: this part's VREFBUF chapter is not RM0481's - not read, so refused");

public:
    VrefOn() = delete;

    static VREFBUF_TypeDef& regs() { return *reinterpret_cast<VREFBUF_TypeDef*>(VREFBUF_BASE); }

    /// The APB3 gate. Idempotent; nothing here closes it.
    static void init() { Rcc::apb3_clock(RCC_APB3ENR_VREFEN, true); }
    static bool bus_clock() { return Rcc::apb3_clock(RCC_APB3ENR_VREFEN); }

    // ---- state, read back (table 315) --------------------------------------------------

    static bool enabled() { return (regs().CSR & VREFBUF_CSR_ENVR) != 0u; }
    /// HIZ: 1 = VREF+ is an input (reset value 0x0000 0002).
    static bool high_impedance() { return (regs().CSR & VREFBUF_CSR_HIZ) != 0u; }
    /// VRR: the output reached its level - evidence only while the buffer
    /// drives (in hold mode the detection stops and the bit keeps its last
    /// state, table 315).
    static bool ready() { return (regs().CSR & VREFBUF_CSR_VRR) != 0u; }
    static VrefScale scale() {
        return static_cast<VrefScale>((regs().CSR & VREFBUF_CSR_VRS) >> VREFBUF_CSR_VRS_Pos);
    }
    /// Whether the block is in the reset state, external reference mode.
    static bool external() { return !enabled() && high_impedance(); }

    /// The `Ref` this block produces: `external` unless the buffer drives.
    static Ref reference() {
        if (!enabled() || high_impedance()) {
            return Ref::external;
        }
        return static_cast<Ref>(static_cast<uint8_t>(scale()) + 1u);
    }

    /// VREFBUF_CCR.TRIM (31.5.2): the factory's trim for the selected scale,
    /// loaded at reset and at every change of VRS. Read-only here: a write
    /// cuts VRS's control of TRIM until the next reset, and 31.5.2 makes a
    /// user trim an ascending sweep - a calibration no program here needs.
    static uint8_t trim() { return static_cast<uint8_t>(regs().CCR & VREFBUF_CCR_TRIM); }

    /**
     * Select a scale with the buffer OFF (VRS "can be programmed only when
     * the VREFBUF is disabled"): the factory's trim for it is loaded into
     * TRIM (31.4), the pad untouched - HIZ is kept set, so the block stays
     * in external mode. The one verb that needs no board's word: it
     * drives nothing. False with the buffer enabled or for a reserved
     * code.
     */
    static bool select_scale(VrefScale s) {
        if (enabled() || static_cast<uint8_t>(s) > 2u) {
            return false;
        }
        regs().CSR = (regs().CSR & ~VREFBUF_CSR_VRS) | VREFBUF_CSR_HIZ |
                     (static_cast<uint32_t>(s) << VREFBUF_CSR_VRS_Pos);
        return true;
    }

    /**
     * Drive VREF+ from the buffer at `s` (ENVR = 1, HIZ = 0), then wait for
     * VRR at most `spins` reads - tSTART 300..650 us with 0.5..1.5 uF on the
     * pad (DS14258 table 108). Refused at compile time where the package
     * bonds VREF+ to VDDA or the board says it is tied (the rule above);
     * false where VRR never rises, the block left driving - disable()
     * then. VDDA must allow the scale (2.8, 2.4 or 2.1 V at least, table
     * 108's normal mode): the program's duty, not checked here.
     */
    template <VrefPlus board_pad>
    static bool enable(VrefScale s, uint32_t spins = 0x400000u) {
        static_assert(vref_plus_pad,
                      "brio Vref: this package bonds VREF+ to VDDA (DS14258: the LQFP64's VDDA/VREF+) - the "
                      "buffer must be kept disabled");
        static_assert(board_pad == VrefPlus::free,
                      "brio Vref: the board ties VREF+ to VDDA (its board file's vref_plus) - driving it would "
                      "fight the supply; the reference stays Ref::external");
        if (enabled()) {
            if (scale() != s) {
                return false;
            }
        } else if (!select_scale(s)) {
            return false;
        }
        regs().CSR = (regs().CSR & ~VREFBUF_CSR_HIZ) | VREFBUF_CSR_ENVR;
        for (uint32_t i = 0; i < spins; ++i) {
            if (ready()) {
                return true;
            }
        }
        return false;
    }

    /// Hold mode (ENVR = 1, HIZ = 1): the reference on, the pad released,
    /// its voltage held by the external capacitor. Refused under the same
    /// compile-time rule as enable() although it drives nothing itself: it
    /// is only meaningful after the buffer charged that capacitor, which
    /// enable() alone does.
    template <VrefPlus board_pad>
    static void hold() {
        static_assert(vref_plus_pad && board_pad == VrefPlus::free,
                      "brio Vref: VREF+ is tied to VDDA here - no buffer mode is available");
        regs().CSR = regs().CSR | VREFBUF_CSR_ENVR | VREFBUF_CSR_HIZ;
    }

    /// Back to the reset state - ENVR = 0 and HIZ = 1, external reference
    /// mode - in one read-modify-write; never table 315's pull-down. The VREF+
    /// capacitor then discharges through the board.
    static void disable() { regs().CSR = (regs().CSR & ~VREFBUF_CSR_ENVR) | VREFBUF_CSR_HIZ; }
};

using Vref = VrefOn<>;

#endif // VREFBUF_BASE

} // namespace brio
