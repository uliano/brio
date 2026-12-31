/*
 * vrefbuf_v1_suite.hpp
 *
 * The test suite of ST's voltage reference buffer, versions 1, 2b and 2a2
 * (brio/st/vrefbuf_v1.hpp): one set of letters for every chip that carries it,
 * and for its model on a PC. It judges the driver against the block's
 * description, the manuals' (RM0444 ch. 17, RM0440 ch. 23, RM0481 ch. 31) and
 * the registers' (brio/st/regs/vrefbuf_v1.hpp).
 *
 * THE BUFFER IS NOT TURNED ON where the board ties VREF+ to VDDA: it would drive
 * against the supply. The desk says which it is, and on such a desk the letters
 * that need the buffer are not even compiled, let alone run: they skip
 * themselves.
 *
 * THE DESK is what every suite asks (test/st/suite_tools.hpp) and:
 *
 *   Unit               the family's buffer, a VrefbufV1 or a type made of one
 *   bench              a TestBench, or anything with its verdicts' verbs
 *   vref_plus          the board's word (VrefPlus)
 *   enable(scale)      Unit's enable() with the board's word, in the family's
 *   hold()             form, and its hold(): on a free pin alone
 *   start_us           how long the output may take with the board's capacitor
 */

#pragma once

#include <stdint.h>

#include "st/vrefbuf_v1.hpp"
#include "util/print.hpp"

#include "suite_tools.hpp"

namespace brio {

template <typename Desk>
class VrefbufV1Suite : SuiteTools<Desk> {
    using Tools = SuiteTools<Desk>;
    using Tools::pause;
    using Tools::say;
    using Tools::us;

    using Unit = typename Desk::Unit;
    using C = typename Unit::Chip;
    using Regs = typename Unit::Regs;
    using Csr = typename Regs::Csr;
    using Ccr = typename Regs::Ccr;
    using Scale = typename C::Scale;
    using Reference = typename C::Reference;

    static constexpr bool tied = Desk::vref_plus != VrefPlus::free;
    static constexpr const char* why = "this board ties VREF+ to VDDA, where the buffer must stay off";

public:
    VrefbufV1Suite() = delete;

    static void letters() {
        auto& b = Desk::bench;
        b.letter('a', "the state of the reset, the levels selected with the buffer off, their trims", off);
        b.letter('b', "each level driven: the registers, the wait, what is refused meanwhile", driven);
        b.letter('c', "hold, and the way back", held);
    }

private:
    static constexpr Scale scale(uint32_t code) { return static_cast<Scale>(code); }
    static constexpr uint32_t idle_csr(uint32_t code) { return Csr::hiz | Csr::vrs.of(code); }

    /// Off, the pin an input, whatever the level: every readback says so.
    static bool resting() {
        return !Unit::enabled() && Unit::high_impedance() && Unit::external() && !Unit::ready() &&
               Unit::reference() == static_cast<Reference>(0);
    }

    // ---- a - nothing driven ------------------------------------------------------

    static void off() {
        auto& b = Desk::bench;
        Unit::init();
        b.verdict("init() opens the clock gate", Unit::bus_clock());
        auto& r = Unit::regs();
        b.verdict("the buffer is off, VREF+ an input, the reference the board's", resting());
        const bool first = Unit::select_scale(scale(0));
        b.verdict("CSR at the description's reset value with the first level", first && r.CSR == Csr::reg.reset);
        const uint8_t factory = Unit::trim();
        b.verdict("CCR holds a trim and no other bit", r.CCR == Ccr::trim.of(factory) && factory != 0u);

        // From the last code to the first, so that every one is a change.
        bool written = true;
        bool rests = true;
        for (uint32_t code = C::scales; code-- != 0u;) {
            written = written && Unit::select_scale(scale(code)) && r.CSR == idle_csr(code) &&
                      Unit::scale() == scale(code);
            rests = rests && resting();
            say("level ", code, ": trim ", Unit::trim());
        }
        b.verdict("select_scale(): each code in VRS and nothing else moved", written);
        b.verdict("the buffer stays off through all of them", rests);
        b.verdict("the first level again has the trim it had", Unit::trim() == factory);

        const uint32_t before = r.CSR;
        b.verdict("a code past the last level is refused, nothing written",
                  !Unit::select_scale(scale(C::scales)) && r.CSR == before);
        const bool last = Unit::select_scale(scale(C::scales - 1u));
        Unit::disable();
        b.verdict("disable() with the buffer off keeps the level and the pin an input",
                  last && r.CSR == idle_csr(C::scales - 1u) && resting());
        (void)Unit::select_scale(scale(0));
    }

    // ---- b - driven ----------------------------------------------------------------

    static void driven() {
        if constexpr (tied) {
            Desk::bench.skip(why);
        } else {
            auto& b = Desk::bench;
            Unit::init();
            auto& r = Unit::regs();
            Unit::disable();
            bool there = true;
            bool named = true;
            bool in_time = true;
            bool again = true;
            bool other = true;
            bool selected = true;
            bool back = true;
            for (uint32_t code = 0; code < C::scales; ++code) {
                const uint32_t t0 = Desk::cycles();
                const bool ok = Desk::enable(scale(code));
                const uint32_t took = Desk::cycles() - t0;
                const uint32_t on = Csr::envr | Csr::vrr | Csr::vrs.of(code);
                say("level ", code, ": there in ", took / us(1), " us");
                there = there && ok && r.CSR == on;
                in_time = in_time && took <= us(Desk::start_us);
                named = named && Unit::enabled() && !Unit::high_impedance() && Unit::ready() && !Unit::external() &&
                        Unit::scale() == scale(code) && Unit::reference() == static_cast<Reference>(code + 1u);
                again = again && Desk::enable(scale(code)) && r.CSR == on;
                other = other && !Desk::enable(scale(code == 0u ? 1u : 0u)) && r.CSR == on;
                selected = selected && !Unit::select_scale(scale(code)) && r.CSR == on;
                Unit::disable();
                back = back && r.CSR == idle_csr(code) && resting();
                pause(us(Desk::start_us));   // the capacitor's, before the next level
            }
            b.verdict("enable(): ENVR set, HIZ clear, the level, and VRR came", there);
            b.verdict("within the data sheet's start-up time", in_time);
            b.verdict("the readbacks and reference() name the level", named);
            b.verdict("enable() at the level it drives answers true at once", again);
            b.verdict("at another it is refused, the buffer undisturbed", other);
            b.verdict("select_scale() is refused while the buffer is on", selected);
            b.verdict("disable(): off, the pin an input, the level kept", back);
        }
    }

    // ---- c - hold --------------------------------------------------------------------

    static void held() {
        if constexpr (tied) {
            Desk::bench.skip(why);
        } else {
            auto& b = Desk::bench;
            Unit::init();
            auto& r = Unit::regs();
            Unit::disable();
            const bool on = Desk::enable(scale(1));
            Desk::hold();
            b.verdict("hold(): ENVR and HIZ set, the level kept, VRR as it was",
                      on && r.CSR == (Csr::envr | Csr::hiz | Csr::vrr | Csr::vrs.of(1)));
            b.verdict("the pin is the capacitor's, so the reference is not the buffer's",
                      Unit::enabled() && Unit::high_impedance() && !Unit::external() &&
                          Unit::reference() == static_cast<Reference>(0));
            b.verdict("enable() takes the pin back",
                      Desk::enable(scale(1)) && r.CSR == (Csr::envr | Csr::vrr | Csr::vrs.of(1)));
            Desk::hold();
            Unit::disable();
            b.verdict("disable() from hold: the state of the reset", r.CSR == idle_csr(1) && resting());
            (void)Unit::select_scale(scale(0));
        }
    }
};

} // namespace brio
