/*
 * vrefbuf_v1.hpp
 *
 * ST's voltage reference buffer: an amplifier inside the chip that can drive
 * the VREF+ pin, the rail the converters measure against, at one of two or
 * three levels. One driver for the three forms of the block whose registers
 * differ in one field, the scale: version 1 (the STM32G0's), 2b (the
 * STM32G4's) and 2a2 (the STM32H5's); it is named after the oldest. A
 * family's `Vref` is this driver over the chip's table, the parameter `C`
 * (VrefbufV1Chip), which gives the block's address, its clock gate, the levels'
 * names and the form of the registers; a program includes its family's
 * vref.hpp. `Vref` is a monostate (a class of static members standing for the
 * one block).
 *
 * The smallest use leaves the buffer as reset left it: off, VREF+ an input,
 * its voltage the board's. A board whose VREF+ is free, with the capacitor the
 * data sheet asks for on it, can have the chip drive it:
 *
 *     using namespace brio;
 *     Vref::init();                                             // the clock gate
 *     if (!Vref::enable<board::vref_plus>(VrefScale::v2_5)) {   // about 1 ms at most
 *         Vref::disable();                                      // it never got there
 *     }
 *
 * Who calls what. Everything here is a setup verb: init() and the readbacks
 * are one access each, select_scale(), hold() and disable() one
 * read-modify-write of VREFBUF_CSR, enable() two of them and a bounded wait for
 * the output with interrupts on - from main() or an active object's handler (an
 * active object is a brio task the kernel serves one event at a time), not from
 * an interrupt handler. Nothing masks interrupts and nothing keeps storage.
 *
 * THE RULE THAT SHAPES THE DRIVER. The block has four modes (RM0444 table 91,
 * RM0440 table 197, RM0481 table 315), and two of them DRIVE THE PIN: ENVR = 1
 * with HIZ = 0 connects the amplifier's output to it, and ENVR = 0 with
 * HIZ = 0, called "buffer off mode", pulls it down to VSSA. On a board that
 * ties VREF+ to VDDA either is a fight with the supply, and where the package
 * bonds the two "the voltage reference buffer is not available and must be kept
 * disabled" (RM0444 17.1). Nothing inside the chip can tell: a VREF+ at VDDA
 * reads the same either way. So the verbs that turn the buffer on - enable()
 * and hold() - take the board's word as a template argument, which its board
 * file states as VrefPlus::free or VrefPlus::tied_to_vdda, and do not compile on
 * the second, nor where the package bonds the two; and the pull-down has no
 * verb at all. disable() returns to the state of the reset, ENVR = 0 with
 * HIZ = 1, never to the pull-down. The readbacks and select_scale() drive
 * nothing and need no word.
 *
 * With the clock gate closed VREFBUF_CSR reads 0, which would be the pull-down
 * and is not: init() opens the gate, and every other verb assumes it did.
 *
 * TRIM holds the factory's calibration, loaded at reset and, where the scale
 * has more than one bit, again at every change of it (RM0481 31.4). It is
 * read-only here: a write ends that loading until the next reset, and a trim of
 * the user's is an ascending sweep against a voltmeter (31.5.2), which no
 * program asks for yet.
 */

#pragma once

#include <stdint.h>

#include <concepts>

#include "st/chip.hpp"
#include "st/regs/vrefbuf_v1.hpp"
#include "util/register.hpp"

namespace brio {

/// The board's word on its VREF+ pin, stated in the board file: tied to VDDA (a
/// package bond, a strap, a resistor) or free for the buffer to drive.
enum class VrefPlus : uint8_t { tied_to_vdda = 0, free = 1 };

/// What the driver asks of a chip beside StChip.
template <typename C>
concept VrefbufV1Chip = StChip<C> && requires(bool on) {
    /// The registers: VrefbufV1RegsOf where VRS stands on this chip.
    typename C::Regs;
    { C::regs() } -> std::same_as<typename C::Regs::template Block<typename C::Word>&>;
    /// The clock gate, written and read. It may be other blocks' too, so the
    /// driver never closes it.
    C::bus_clock(on);
    { C::bus_clock() } -> std::same_as<bool>;
    /// The levels: an enumeration whose values are VRS's codes, from 0, and how
    /// many there are.
    typename C::Scale;
    { C::scales } -> std::convertible_to<uint8_t>;
    /// What the converters measure against: 0 the board's rail, and 1 more than
    /// a level's code that level.
    typename C::Reference;
    /// Whether the package brings VREF+ out on a pin of its own, as far as the
    /// chip's tables know.
    { C::pin } -> std::convertible_to<bool>;
    /// How many reads of VRR enable() makes at most.
    { C::ready_spins } -> std::convertible_to<uint32_t>;
};

/// The block: a family's Vref.
template <VrefbufV1Chip C>
class VrefbufV1 {
public:
    VrefbufV1() = delete;

    using Chip = C;
    using Regs = typename C::Regs;
    using Scale = typename C::Scale;
    using Reference = typename C::Reference;

    [[gnu::always_inline]] static auto& regs() { return C::regs(); }

    /// The clock gate. Idempotent; nothing here closes it.
    static void init() { C::bus_clock(true); }
    static bool bus_clock() { return C::bus_clock(); }

    // ---- the state, read back ----------------------------------------------------

    static bool enabled() { return (regs().CSR & Csr::envr) != 0u; }
    /// HIZ: whether VREF+ is an input, as reset leaves it.
    static bool high_impedance() { return (regs().CSR & Csr::hiz) != 0u; }
    /// VRR: the output reached its level. It says so only while the buffer
    /// drives: in hold mode the detection is off and the bit keeps its last
    /// state.
    static bool ready() { return (regs().CSR & Csr::vrr) != 0u; }
    static Scale scale() { return static_cast<Scale>(Csr::vrs.in(regs().CSR)); }
    /// Whether the block is as reset leaves it: off, the pin an input.
    static bool external() { return (regs().CSR & (Csr::envr | Csr::hiz)) == Csr::hiz; }

    /// What the converters measure against: the board's rail unless the buffer
    /// drives.
    static Reference reference() {
        const uint32_t csr = regs().CSR;
        if ((csr & (Csr::envr | Csr::hiz)) != Csr::envr) {
            return static_cast<Reference>(0);
        }
        return static_cast<Reference>(Csr::vrs.in(csr) + 1u);
    }

    /// VREFBUF_CCR.TRIM, 0..63: the factory's, see above.
    static uint8_t trim() { return static_cast<uint8_t>(Regs::Ccr::trim.in(regs().CCR)); }

    // ---- the verbs ------------------------------------------------------------------

    /// Select a level with the buffer off, the pin left an input. False, with
    /// nothing written, while the buffer is on - "the software can program this
    /// bitfield only when the VREFBUF is disabled" (31.5.1) - or for a code that
    /// is none of the levels.
    static bool select_scale(Scale s) {
        const uint32_t csr = regs().CSR;
        if ((csr & Csr::envr) != 0u || static_cast<uint8_t>(s) >= C::scales) {
            return false;
        }
        regs().CSR = (csr & ~Csr::vrs) | Csr::hiz | Csr::vrs.of(static_cast<uint32_t>(s));
        return true;
    }

    /// Drive VREF+ at `s`, then wait for the output to get there, at most
    /// `spins` reads: the data sheets give it under a millisecond with the
    /// capacitor they ask for. False if it does not, the block left driving,
    /// disable() then; false too, with nothing written, while the buffer is on
    /// at another level. VDDA must allow the level, which is the program's to
    /// know.
    template <VrefPlus board_pin>
    static bool enable(Scale s, uint32_t spins = C::ready_spins) {
        permitted<board_pin>();
        return drive(s, spins);
    }

    /// Hold: the reference on, the pin released, its voltage what the external
    /// capacitor keeps. Meaningful only after enable() charged that capacitor.
    template <VrefPlus board_pin>
    static void hold() {
        permitted<board_pin>();
        let_go();
    }

    /// Back to the board's rail: the buffer off, the pin an input, the level
    /// left selected. The capacitor then discharges through the board.
    static void disable() { regs().CSR = (regs().CSR & ~Csr::envr) | Csr::hiz; }

protected:
    /// enable() and hold() without the board's word: for a family whose verbs
    /// take it in another form.
    static bool drive(Scale s, uint32_t spins) {
        if (enabled()) {
            if (scale() != s) {
                return false;
            }
        } else if (!select_scale(s)) {
            return false;
        }
        regs().CSR = (regs().CSR & ~Csr::hiz) | Csr::envr;
        for (uint32_t i = 0; i < spins; ++i) {
            if (ready()) {
                return true;
            }
        }
        return false;
    }
    static void let_go() { regs().CSR = regs().CSR | Csr::envr | Csr::hiz; }
    /// The same, and only while the buffer is on: that it is on is then the
    /// board's word, given to drive(). False, nothing written, while it is off.
    static bool let_go_if_on() {
        if (!enabled()) {
            return false;
        }
        let_go();
        return true;
    }

private:
    using Csr = typename Regs::Csr;

    template <VrefPlus board_pin>
    static constexpr void permitted() {
        static_assert(C::pin, "brio Vref: this package bonds VREF+ to VDDA - the buffer must be kept disabled");
        static_assert(board_pin == VrefPlus::free,
                      "brio Vref: the board ties VREF+ to VDDA (its board file's word) - driving it would fight the "
                      "supply; the converters' reference stays the board's rail");
    }
};

} // namespace brio
