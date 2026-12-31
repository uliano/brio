/*
 * desk_reboot.hpp (test/st)
 *
 * What a watchdog's suite asks of a board beside the family's desk: a token
 * in memory that a reset keeps, the reset flags read once at boot, a console
 * drained before a reset, an interrupt line opened by name (test/st/reboot.hpp
 * and the heads of the two suites say what each is for). A program names its
 * family's desk and its reset flags, and adds the block's table:
 *
 *     #include "../../../test/st/desk_stm32h5.hpp"
 *     #include "../../../test/st/desk_reboot.hpp"
 *     #include "stm32h5/reset.hpp"
 *
 *     struct Desk : brio::StRebootDesk<brio::Stm32h5Desk, brio::Reset, brio::ResetFlag> {
 *         using Chip = brio::Stm32h5Wwdg;
 *     };
 *
 * `Source` has take_flags(), which reads the flags and clears them; `Flag`
 * has their masks: independent_watchdog, window_watchdog, pin.
 */

#pragma once

#include <stdint.h>

#include "util/test_wait.hpp"

#include "reboot.hpp"

namespace brio {

/// Neither loaded nor cleared by the start-up code (each project's ld/), and
/// kept across a system reset. Inline, as the platform's own object in this
/// section is: GCC refuses to mix the two kinds in one.
[[gnu::section(".noinit")]] inline volatile RebootToken st_reboot_token;

template <typename Base, typename Source, typename Flag>
struct StRebootDesk : Base {
    static volatile RebootToken& token() { return st_reboot_token; }

    struct Ruler {
        static uint32_t now() { return Base::cycles(); }
        static constexpr uint32_t hz() { return Base::Clock::hz; }
    };

    static void begin(const char* title) {
        flags_ = Source::take_flags();
        Base::begin(title);
    }

    /// One watchdog's flag alone, but for the pin's: every internal reset
    /// drives NRST low, so the pin's flag rises with each.
    static StReset ended_by() {
        const uint32_t named = flags_ & ~Flag::pin;
        if (named == Flag::independent_watchdog) {
            return StReset::independent;
        }
        return named == Flag::window_watchdog ? StReset::window : StReset::other;
    }

    static void drain() { (void)console_drain<Ruler, typename Base::Console>(); }

    /// The access runs as any other: what the peripheral makes of it is the
    /// letter's question.
    template <typename F>
    static void probe(F&& access) {
        access();
    }

    static void enable(IRQn_Type line) { Nvic::enable(line); }
    static void disable(IRQn_Type line) { Nvic::disable(line); }

private:
    static inline uint32_t flags_ = 0;
};

} // namespace brio
