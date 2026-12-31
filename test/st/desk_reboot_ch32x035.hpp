/*
 * desk_reboot_ch32x035.hpp (test/st)
 *
 * test/st/desk_reboot.hpp on a CH32X035, whose stratum has the reset flags
 * among the clock's verbs (brio/ch32x035/clock.hpp) and no type of their own:
 * the two names a reboot desk asks for are given here, over RCC_RSTSCKR
 * (CH32X035RM 3.4.8).
 */

#pragma once

#include "desk_ch32x035.hpp"

#include "desk_reboot.hpp"

namespace brio {

struct Ch32x035ResetFlags {
    static uint32_t take_flags() {
        const uint32_t flags = Rcc::reset_flags();
        Rcc::clear_reset_flags();
        return flags;
    }
};

struct Ch32x035ResetFlag {
    static constexpr uint32_t independent_watchdog = rcc_iwdgrstf;
    static constexpr uint32_t window_watchdog = rcc_wwdgrstf;
    static constexpr uint32_t pin = rcc_pinrstf;
};

using Ch32x035RebootDesk = StRebootDesk<Ch32x035Desk, Ch32x035ResetFlags, Ch32x035ResetFlag>;

} // namespace brio
