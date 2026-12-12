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
 * The two watchdogs of this family (RM0481 ch. 49 and ch. 50), and the rule
 * for each - a kick where a kick is always safe, none where it is not:
 *  - the IWDG: a refresh - 0xAAAA in KR, which reloads RLR into the
 *    counter - is early, and resets the part, only when a window is set:
 *    IWDG_WINR's WIN below RLR's RL (at or above it, the reset values
 *    0x0FFF both, there is no window; RM0481 49.4.4). Without one, serve()
 *    writes the key at every poll: a running IWDG is served whatever its
 *    period, a stopped one is left as it was (only 0xCCCC starts it).
 *    That covers the IWDG an IWDG_SW option byte starts before any
 *    software runs - with its reset values, no window - and one a program
 *    armed without one, alike: neither can be stopped. With a window, the
 *    IWDG's counter is not readable and nothing tells where in its period
 *    it stands, so no kick is safe and none is timed: refused() is true
 *    and the wait asks its source once and gives up. Only a program sets
 *    a window (WINR updates only once the IWDG runs, stm32h5/reset.hpp),
 *    so a program that runs a windowed IWDG starts its sources before it
 *    arms the window. A STANDBY KEEPS THE WINDOW: the IWDG lies outside
 *    the core domain, whose registers alone a Standby exit resets (RM0481
 *    11.3.1), so the program woken from a Standby finds its IWDG running
 *    with the window it armed, at boot, before its own Clock::init(). An
 *    HSE wait there asks once and answers false - the HSE is off after
 *    the exit and is never ready at the first ask - so the clock init
 *    fails at every such wake (an LSE, kept running in the backup domain
 *    through the Standby, is normally ready at that first ask). A program
 *    that sleeps in Standby and needs the HSE at the wake runs its IWDG
 *    without a window, or brings the clock up on the HSI and starts the
 *    HSE itself once it can place its own refreshes.
 *  - the WWDG has a window: a refresh is legal only while the counter T
 *    is at or below W and above 0x3F, and its time-out is the counter
 *    falling from 0x40 to 0x3F. It runs once WDGA is set - by software,
 *    or by the WWDG_SW option byte at reset - behind its bus clock
 *    (RCC_APB1LENR.WWDGEN). When it runs with W = 0x7F, the reset value, every refresh is in the window, so
 *    serve() refreshes it (T = 0x7F; WDGA, written 0, stays set) and the
 *    program finds a window as open as it left it. With W under 0x7F a
 *    refresh from here could land before a later one of the program's
 *    that its own schedule puts early, so serve() refreshes nothing and
 *    ends the wait instead once T has fallen half the way from where the
 *    wait found it to 0x40: the counter is its own clock, so the program
 *    gets the other half to serve its window, whatever the APB clock is.
 */

#pragma once

#include <stdint.h>

#include "stm32h5xx.h"

namespace brio {

class WatchdogDuringWait {
public:
    WatchdogDuringWait() {
        refused_ = (IWDG->WINR & IWDG_WINR_WIN_Msk) < (IWDG->RLR & IWDG_RLR_RL_Msk);
        wwdg_ = (RCC->APB1LENR & RCC_APB1LENR_WWDGEN) != 0u && (WWDG->CR & WWDG_CR_WDGA) != 0u;
        if (wwdg_) {
            open_ = (WWDG->CFR & WWDG_CFR_W) == WWDG_CFR_W;
            const uint8_t t = static_cast<uint8_t>(WWDG->CR & WWDG_CR_T);
            floor_ = t > 0x40u ? static_cast<uint8_t>(0x40u + (t - 0x40u) / 2u) : 0x40u;
        }
    }

    /// Whether the wait may not wait at all: an IWDG with a window runs.
    bool refused() const { return refused_; }

    /// One poll's worth: the IWDG refreshed, the WWDG refreshed where its
    /// window is open. False once a windowed WWDG has fallen to the mark
    /// the wait ends at.
    bool serve() {
        if (refused_) {
            return false;
        }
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
    bool refused_ = false;
    bool wwdg_ = false;
    bool open_ = false;
    uint8_t floor_ = 0x40u;
};

} // namespace brio
