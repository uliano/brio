/*
 * watchdog_wait.hpp
 *
 * What a bounded wait for a clock source does about a watchdog that runs
 * meanwhile. A crystal or an external clock that never starts makes the
 * HSE's and the LSE's waits long - the LSE's is seconds - and a watchdog
 * running through them resets the part inside the wait, before the
 * caller's fallback, at every boot. The waits that may meet one
 * (Rcc::hse_wait_ready(), RtcDomain::lse_wait_ready()) build a
 * WatchdogDuringWait at their start and call its serve() at every poll.
 * Main context, like the waits; it masks nothing and waits for nothing.
 *
 * The two watchdogs of this family (RM0090 ch. 21 and 22), and the rule
 * for each - a kick where a kick is always safe, a shorter wait where it
 * is not:
 *  - the IWDG has no window on this family (no WINR, 21.4: KR, PR, RLR,
 *    SR, stm32f4/reset.hpp's fact 3), so a refresh - 0xAAAA in KR, which
 *    reloads RLR into the counter (21.3) - is never early. serve() writes
 *    it at every poll: a running IWDG is served whatever its period, a
 *    stopped one is left as it was (the key reloads a counter that is not
 *    counting; only 0xCCCC starts it). This covers the IWDG a WDG_SW
 *    option byte starts before any software runs, and one a program
 *    armed, alike: it cannot be stopped (21.3), and there is no bit that
 *    says it runs.
 *  - the WWDG has a window: a refresh is legal only while the counter T
 *    is at or below W and above 0x3F (22.3), and its time-out is the
 *    counter falling from 0x40 to 0x3F. It runs only once WDGA is set,
 *    by software, behind its bus clock (RCC_APB1ENR.WWDGEN, 22.6.1). When
 *    it runs with W = 0x7F every refresh is in the window, so serve()
 *    refreshes it (T = 0x7F; WDGA, written 0, stays set) and the program
 *    finds a window as open as it left it. With W under 0x7F a refresh
 *    from here could land before a later one of the program's that its
 *    own schedule puts early, so serve() refreshes nothing and ends the
 *    wait instead once T has fallen half the way from where the wait
 *    found it to 0x40: the counter is its own clock, so the program gets
 *    the other half to serve its window, whatever PCLK1 is.
 */

#pragma once

#include <stdint.h>

#include "stm32f4xx.h"

namespace brio {

class WatchdogDuringWait {
public:
    WatchdogDuringWait() {
        wwdg_ = (RCC->APB1ENR & RCC_APB1ENR_WWDGEN) != 0u && (WWDG->CR & WWDG_CR_WDGA) != 0u;
        if (wwdg_) {
            open_ = (WWDG->CFR & WWDG_CFR_W) == WWDG_CFR_W;
            const uint8_t t = static_cast<uint8_t>(WWDG->CR & WWDG_CR_T);
            floor_ = t > 0x40u ? static_cast<uint8_t>(0x40u + (t - 0x40u) / 2u) : 0x40u;
        }
    }

    /// Whether the wait may not start at all: never on this family (the
    /// IWDG has no window to refuse for).
    static constexpr bool refused() { return false; }

    /// One poll's worth: the IWDG refreshed, the WWDG refreshed where its
    /// window is open. False once a windowed WWDG has fallen to the mark
    /// the wait ends at.
    bool serve() {
        IWDG->KR = 0xAAAAu;
        if (wwdg_) {
            if (open_) {
                WWDG->CR = WWDG_CR_T;
            } else if (static_cast<uint8_t>(WWDG->CR & WWDG_CR_T) <= floor_) {
                return false;
            }
        }
        return true;
    }

    /// The counter value a windowed WWDG ends the wait at (0 when none).
    uint8_t floor() const { return wwdg_ && !open_ ? floor_ : 0u; }

private:
    bool wwdg_ = false;
    bool open_ = false;
    uint8_t floor_ = 0x40u;
};

} // namespace brio
