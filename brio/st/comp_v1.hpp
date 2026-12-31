/*
 * comp_v1.hpp
 *
 * ST's analog comparator, versions 1 and 2, written once for every family
 * that carries one. A program uses it to know when a voltage crosses a
 * threshold without sampling it: the output raises an EXTI line, triggers
 * or stops a timer, reaches a pad, or is read as one bit.
 *
 *  CompV1<Chip>   one comparator. A class with static members and no
 *                 instances.
 *
 * The two versions are one register, with the same fields at the same
 * places, some wider and some of one version alone; the driver reads which
 * off the version's description (Chip::Regs):
 *
 *   version 1 (regs/comp_v1.hpp)   two speeds, and the window: two
 *                                  comparators on one input
 *   version 2 (regs/comp_v2.hpp)   eight steps of hysteresis, and the bits
 *                                  that power the divider of the internal
 *                                  reference
 *
 * A program never writes this name. It includes its family's comp.hpp,
 * which binds the driver to the chip's table as `Comp<n>` and names the
 * version's words `CompConfig`, `CompPositive`, `CompNegative`,
 * `CompHysteresis`. What a version lacks is not a member there.
 *
 *     using Limit = brio::Comp<1>;
 *     constexpr brio::CompConfig cfg{.positive = brio::CompPositive::input1,
 *                                    .negative = brio::CompNegative::vrefint_half};
 *     Limit::init();
 *     if (!Limit::claim_inputs(cfg) || !Limit::configure(cfg)) { ... }
 *     ...                                  // the EXTI line's edge, and its vector
 *     (void)Limit::enable(true);
 *
 * THE ORDER is the manuals' (RM0444 18.5, RM0440 24.5): the EXTI line first,
 * then its vector, the comparator last, so that what the output does while
 * it starts meets a line already set. The output means something once
 * `start_us` has passed, and `scaler_start_us` where the threshold is
 * VREFINT or a part of it; no verb waits for either.
 *
 * WHICH CONTEXT CALLS WHAT. init(), claim_inputs(), configure(), enable(),
 * lock() and release() are setup's, in main() or in a handler of the active
 * object that owns the comparator: each rewrites a register from what it
 * read, so two contexts must not call them together. value() and the other
 * reads are one load, from any context. No verb waits or masks interrupts,
 * and there is no interrupt body here: the interrupt is the EXTI line's,
 * served by the family's exti.hpp.
 *
 * Section numbers without a document are RM0444 Rev 6's (the STM32G0's
 * manual, chapter 18, version 1); version 2 is RM0440 Rev 9 chapter 24.
 *
 * FOUR FACTS OF THE BLOCK shape what is below. What was measured is in
 * docs/st/comp_v1.md with the chip it was measured on.
 *
 * 1. Inside the chip only thresholds are found. The minus input takes the
 *    DAC's channels and the internal reference, whole or divided; the plus
 *    input takes pads (18.3.2; RM0440 24.3.2). A signal to compare always
 *    arrives on a pad.
 *
 * 2. LOCK is one way: it makes the register read-only, itself included,
 *    until the chip is reset (18.3.4; RM0440 24.3.4). Every verb that
 *    writes refuses while it stands.
 *
 * 3. The register sits among SYSCFG's and shares its clock gate (18.3.3;
 *    RM0440 24.3.3). init() opens it and release() leaves it open, for the
 *    EXTI's multiplexer is behind it as well. The comparator itself needs no
 *    clock: it works on in Stop.
 *
 * 4. VALUE is not the same bit in the two manuals. On version 1 it is the
 *    output "after the polarity selector and blanking" (18.6.1), on version
 *    2 "before" them (RM0440 24.6.1). So value() of an inverted or blanked
 *    comparator is read with the version in mind; the output that reaches the
 *    EXTI line, the timers and the pad has both applied on either.
 */

#pragma once

#include <stdint.h>

#include <concepts>
#include <type_traits>

#include "st/chip.hpp"
#include "st/regs/comp_v1.hpp"
#include "st/regs/comp_v2.hpp"
#include "util/register.hpp"

namespace brio {

// =============================================================================
// Vocabulary: each version's inputs, hysteresis and setting
// =============================================================================

/// Version 1's plus input: one of three pads, which differ by comparator
/// (positive_pin() says which), or nothing.
enum class CompV1Positive : uint8_t { input0 = 0, input1 = 1, input2 = 2, open = 3 };

/// Version 1's minus input: the internal reference or a part of it, a DAC
/// channel, or a pad (negative_pin() says which).
enum class CompV1Negative : uint8_t {
    vrefint_quarter = 0,
    vrefint_half = 1,
    vrefint_three_quarters = 2,
    vrefint = 3,
    dac_channel1 = 4,
    dac_channel2 = 5,
    input6 = 6,
    input7 = 7,
    input8 = 8,
};

/// Version 1's hysteresis. The data sheet gives the millivolts.
enum class CompV1Hysteresis : uint8_t { none = 0, low = 1, medium = 2, high = 3 };

/// Version 1's speed against its consumption (18.3.8). The two other codes
/// are reserved.
enum class CompV1Power : uint8_t { high_speed = 0, medium_speed = 1 };

/// Version 2's plus input: one of two pads.
enum class CompV2Positive : uint8_t { input0 = 0, input1 = 1 };

/// Version 2's minus input. `fast_dac` and `slow_dac` are a DAC channel that
/// differs by comparator; the family's table says which.
enum class CompV2Negative : uint8_t {
    vrefint_quarter = 0,
    vrefint_half = 1,
    vrefint_three_quarters = 2,
    vrefint = 3,
    fast_dac = 4,
    slow_dac = 5,
    input6 = 6,
    input7 = 7,
};

/// Version 2's hysteresis (RM0440 24.6.1), nominal.
enum class CompV2Hysteresis : uint8_t {
    none = 0,
    mv10 = 1,
    mv20 = 2,
    mv30 = 3,
    mv40 = 4,
    mv50 = 5,
    mv60 = 6,
    mv70 = 7,
};

/// A pad: the port's letter and the pin's number. `valid` is false for a
/// choice that is no pad, or a pad the part has not.
struct CompPad {
    char port = 0;
    uint8_t pin = 0;
    bool valid = false;
};

/// A comparator of version 1. `Blanking` is the family's word for the
/// signals that blank the output; its zero value is none.
template <typename Blanking>
struct CompV1Config {
    CompV1Positive positive = CompV1Positive::open;
    CompV1Negative negative = CompV1Negative::vrefint_half;
    CompV1Hysteresis hysteresis = CompV1Hysteresis::none;
    CompV1Power power = CompV1Power::high_speed;
    bool inverted = false;        ///< the output is high while plus is below minus
    /// Take the partner's plus input instead of `positive`: two comparators
    /// watch one pad (18.3.5). window_partner says whose.
    bool window_input = false;
    /// The output is this comparator's VALUE xor its partner's: whether the
    /// input is between the two thresholds.
    bool window_output = false;
    Blanking blanking{};
};

/// A comparator of version 2.
template <typename Blanking>
struct CompV2Config {
    CompV2Positive positive = CompV2Positive::input0;
    CompV2Negative negative = CompV2Negative::vrefint_half;
    CompV2Hysteresis hysteresis = CompV2Hysteresis::none;
    bool inverted = false;        ///< the output is high while plus is below minus
    Blanking blanking{};
};

/// Whether a description has version 1's window and speed, and version 2's
/// powered divider.
template <typename Regs>
concept CompHasWindow = requires { Regs::Csr::winmode; };
template <typename Regs>
concept CompHasScaler = requires { Regs::Csr::scalen; };

namespace detail {
template <typename Regs, typename Blanking>
struct CompWords;
template <typename Blanking>
struct CompWords<CompV1Regs, Blanking> {
    using Positive = CompV1Positive;
    using Negative = CompV1Negative;
    using Hysteresis = CompV1Hysteresis;
    using Config = CompV1Config<Blanking>;
    static constexpr Positive open = Positive::open;
    static constexpr uint8_t last_positive = 3;
    static constexpr uint8_t last_negative = 8;
    static constexpr uint8_t last_hysteresis = 3;
};
template <typename Blanking>
struct CompWords<CompV2Regs, Blanking> {
    using Positive = CompV2Positive;
    using Negative = CompV2Negative;
    using Hysteresis = CompV2Hysteresis;
    using Config = CompV2Config<Blanking>;
    static constexpr uint8_t last_positive = 1;
    static constexpr uint8_t last_negative = 7;
    static constexpr uint8_t last_hysteresis = 7;
};
} // namespace detail

/// The words of a table's version.
template <typename C>
using CompV1Words = detail::CompWords<typename C::Regs, typename C::Blanking>;

// =============================================================================
// What the driver asks of the chip's table
// =============================================================================

/**
 * One comparator of a chip, over the layer every driver asks for (StChip).
 * `positive_pin` and `negative_pin` answer an invalid pad for a choice that
 * is none, `negative_present` whether the part has the source a choice of
 * the minus input names, `blanking_valid` whether this comparator can be
 * blanked by a signal.
 */
template <typename C>
concept CompV1Chip =
    StChip<C> &&
    (std::same_as<typename C::Regs, CompV1Regs> || std::same_as<typename C::Regs, CompV2Regs>) &&
    requires(typename CompV1Words<C>::Positive p, typename CompV1Words<C>::Negative m, typename C::Blanking b,
             CompPad pad, uint32_t code) {
        { C::instance } -> std::convertible_to<uint8_t>;
        /// Whether the part has it, and whether its manual was read.
        { C::present() } -> std::same_as<bool>;
        { C::known() } -> std::same_as<bool>;
        { C::regs() } -> std::same_as<typename C::Regs::template Block<typename C::Word>&>;
        C::bus_clock(true);
        { C::bus_clock() } -> std::same_as<bool>;
        { C::irq() } -> std::same_as<typename C::Irq>;
        { C::exti_line } -> std::convertible_to<uint8_t>;
        { C::positive_pin(p) } -> std::same_as<CompPad>;
        { C::negative_pin(m) } -> std::same_as<CompPad>;
        { C::negative_present(m) } -> std::same_as<bool>;
        { C::blanking_valid(b) } -> std::same_as<bool>;
        { C::blanking_code(b) } -> std::same_as<uint32_t>;
        { C::blanking_from(code) } -> std::same_as<typename C::Blanking>;
        /// The pad analog, with no pull, its port's clock open.
        C::analog_pad(pad);
        /// The data sheet's longest times from EN, and from the reference's
        /// divider powered, to an output that means something.
        { C::start_us } -> std::convertible_to<uint32_t>;
        { C::scaler_start_us } -> std::convertible_to<uint32_t>;
    } &&
    (!CompHasWindow<typename C::Regs> || requires {
        /// Whose plus input window_input borrows; 0 for none.
        { C::window_partner } -> std::convertible_to<uint8_t>;
    });

/// Whether comparator C can be set to `c`: the one judge, for a
/// static_assert in the program and for configure().
template <CompV1Chip C>
constexpr bool comp_v1_config_valid(const typename CompV1Words<C>::Config& c) {
    using Words = CompV1Words<C>;
    if (!C::present() || !C::known() || static_cast<uint8_t>(c.positive) > Words::last_positive ||
        static_cast<uint8_t>(c.negative) > Words::last_negative ||
        static_cast<uint8_t>(c.hysteresis) > Words::last_hysteresis) {
        return false;
    }
    bool wants_pad = true;
    if constexpr (requires { Words::open; }) {
        wants_pad = c.positive != Words::open;
    }
    if (wants_pad && !C::positive_pin(c.positive).valid) {
        return false;
    }
    if (!C::negative_present(c.negative) || !C::blanking_valid(c.blanking)) {
        return false;
    }
    if constexpr (CompHasWindow<typename C::Regs>) {
        if (static_cast<uint8_t>(c.power) > static_cast<uint8_t>(CompV1Power::medium_speed)) {
            return false;
        }
        if ((c.window_input || c.window_output) && C::window_partner == 0u) {
            return false;
        }
    }
    return true;
}

// =============================================================================
// The resource
// =============================================================================

template <CompV1Chip C>
class CompV1 {
    static_assert(C::present(), "brio Comp: this part has no comparator of that number");
    static_assert(!C::present() || C::known(),
                  "brio Comp: this part's manual was not read, so its comparator is refused");

    using Regs = typename C::Regs;
    using Csr = typename Regs::Csr;
    using Words = CompV1Words<C>;
    static constexpr bool has_window = CompHasWindow<Regs>;
    static constexpr bool has_scaler = CompHasScaler<Regs>;

public:
    CompV1() = delete;

    using Table = C;
    using Positive = typename Words::Positive;
    using Negative = typename Words::Negative;
    using Hysteresis = typename Words::Hysteresis;
    using Config = typename Words::Config;
    using Blanking = typename C::Blanking;

    static constexpr uint8_t index = C::instance;
    /// The EXTI line the output raises, for the family's exti.hpp: a
    /// configurable one, so an edge is chosen first.
    static constexpr uint8_t exti_line = C::exti_line;
    /// The vector of that line, which other sources share.
    static constexpr typename C::Irq irq() { return C::irq(); }
    /// How long the program lets pass, at most, before the output means
    /// something: from enable(true), and from a configure() that chose
    /// VREFINT or a part of it.
    static constexpr uint32_t start_us = C::start_us;
    static constexpr uint32_t scaler_start_us = C::scaler_start_us;
    /// Whose plus input window_input borrows (18.6.1 to 18.6.3); 0: nobody's.
    static constexpr uint8_t window_partner = [] {
        if constexpr (has_window) {
            return static_cast<uint8_t>(C::window_partner);
        } else {
            return uint8_t{0};
        }
    }();

    static typename Regs::template Block<typename C::Word>& regs() { return C::regs(); }

    static constexpr CompPad positive_pin(Positive s) { return C::positive_pin(s); }
    static constexpr CompPad negative_pin(Negative s) { return C::negative_pin(s); }
    static constexpr bool config_valid(const Config& c) { return comp_v1_config_valid<C>(c); }

    /// Open the clock gate of the register, before any other verb. Never
    /// closed here (the opening comment, fact 3).
    static void init() { C::bus_clock(true); }
    static bool bus_clock() { return C::bus_clock(); }

    /// Put the pads `c` names in analog mode, with no pull. False, no pad
    /// touched, for a setting the part cannot have.
    static bool claim_inputs(const Config& c) {
        if (!config_valid(c)) {
            return false;
        }
        for (const CompPad pad : {C::positive_pin(c.positive), C::negative_pin(c.negative)}) {
            if (pad.valid) {
                C::analog_pad(pad);
            }
        }
        return true;
    }

    /// Write the whole setting, one store, and leave the comparator off.
    /// False, nothing written, for a setting the part cannot have and while
    /// the register is locked.
    static bool configure(const Config& c) {
        if (!config_valid(c) || locked()) {
            return false;
        }
        regs().CSR = word(c);
        return true;
    }

    /// Turn it on or off. False, nothing written, while locked.
    static bool enable(bool on) {
        const uint32_t now = regs().CSR;
        if ((now & Csr::lock) != 0u) {
            return false;
        }
        regs().CSR = on ? now | Csr::en : now & ~Csr::en.mask;
        return true;
    }
    static bool enabled() { return (regs().CSR & Csr::en) != 0u; }

    /// VALUE: the output as the version's register gives it (the opening
    /// comment, fact 4).
    static bool value() { return (regs().CSR & Csr::value) != 0u; }

    // ---- the setting, read back ------------------------------------------------

    static Positive positive() { return static_cast<Positive>(Csr::inpsel.in(regs().CSR)); }
    static Negative negative() { return static_cast<Negative>(Csr::inmsel.in(regs().CSR)); }
    static Hysteresis hysteresis() { return static_cast<Hysteresis>(Csr::hyst.in(regs().CSR)); }
    static bool inverted() { return (regs().CSR & Csr::polarity) != 0u; }
    static Blanking blanking() { return C::blanking_from(Csr::blanksel.in(regs().CSR)); }
    static CompV1Power power()
        requires has_window
    {
        return static_cast<CompV1Power>(Csr::pwrmode.in(regs().CSR));
    }
    static bool window_input()
        requires has_window
    {
        return (regs().CSR & Csr::winmode) != 0u;
    }
    static bool window_output()
        requires has_window
    {
        return (regs().CSR & Csr::winout) != 0u;
    }

    // ---- the lock --------------------------------------------------------------

    static bool locked() { return (regs().CSR & Csr::lock) != 0u; }
    /// Make the register read-only until the next reset of the chip. There is
    /// no way back: this is for a protection that a program gone wrong must
    /// not be able to turn off.
    static void lock() { regs().CSR = regs().CSR | Csr::lock; }

    /// Off, and the register as a reset leaves it. False, nothing written,
    /// while locked. The pads stay analog.
    static bool release() {
        if (locked()) {
            return false;
        }
        regs().CSR = Csr::reg.reset;
        return true;
    }

private:
    static constexpr uint32_t word(const Config& c) {
        uint32_t w = Csr::inmsel.of(static_cast<uint32_t>(c.negative)) |
                     Csr::inpsel.of(static_cast<uint32_t>(c.positive)) |
                     Csr::hyst.of(static_cast<uint32_t>(c.hysteresis)) |
                     Csr::blanksel.of(C::blanking_code(c.blanking)) | (c.inverted ? Csr::polarity.mask : 0u);
        if constexpr (has_window) {
            w |= Csr::pwrmode.of(static_cast<uint32_t>(c.power)) | (c.window_input ? Csr::winmode.mask : 0u) |
                 (c.window_output ? Csr::winout.mask : 0u);
        }
        if constexpr (has_scaler) {
            // RM0440 24.6.1: with SCALEN clear the four VREFINT choices "should
            // not be selected"; with BRGEN clear the three divided ones
            // "receive VREFINT voltage". Each comparator asks for what its own
            // threshold needs, and the scaler runs while any of them asks.
            if (c.negative <= Negative::vrefint) {
                w |= Csr::scalen;
            }
            if (c.negative < Negative::vrefint) {
                w |= Csr::brgen;
            }
        }
        return w;
    }
};

} // namespace brio
