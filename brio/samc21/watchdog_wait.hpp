/*
 * watchdog_wait.hpp
 *
 * What a bounded wait for a clock source does about the watchdog when it
 * runs meanwhile. A crystal that never starts makes XOSC's and XOSC32K's
 * waits long - up to 40 000 000 polls each, seconds - and a watchdog
 * running through them resets the part inside the wait, before the
 * caller's fallback. Xosc::init(), Xosc32k::init() and the DPLL's waits
 * (every wait of Fdpll::init() - its synchronizations and its output -
 * and Fdpll::wait_locked(): a reference that never comes) build a
 * WatchdogDuringWait at their start and call its serve() at every poll.
 * Main context, like the waits; it masks nothing and waits for nothing.
 *
 * The WDT (DS60001479 ch. 23) can be running before any software: CTRLA's
 * ENABLE, ALWAYSON and WEN and CONFIG's periods are loaded from the NVM
 * User Row at power-on (23.6.2.2; samc21/reset.hpp's fact 3). The rule -
 * a kick where a kick is always safe, none where it is not:
 *  - stopped (CTRLA's ENABLE and ALWAYSON both clear): nothing to do;
 *    either bit set runs the WDT (23.6.8.1: in Always-On mode it runs
 *    whatever ENABLE says);
 *  - Normal mode (CTRLA.WEN clear): a clear - the key 0xA5 in CLEAR -
 *    restarts the time-out period whenever it comes, so serve() writes it
 *    at every poll whose previous clear has synchronized (SYNCBUSY.CLEAR
 *    clear: the write is posted and crosses into the WDT's clock domain,
 *    samc21/reset.hpp's Watchdog::clear()), the key and nothing else (any
 *    other value resets the part, 23.6.2.4);
 *  - Window mode (CTRLA.WEN set): a clear inside the closed window resets
 *    the part as a missing one does, the counter is not readable and the
 *    period's clock is OSCULP32K, which nothing here can time against; so
 *    no clear is safe and none is timed: refused() is true and the wait
 *    asks its source once and gives up. A program whose User Row arms a
 *    window mode at power-on, or that arms one itself, gets its crystals
 *    refused by these two waits rather than reset inside them.
 */

#pragma once

#include <stdint.h>

#include "sam.h"

namespace brio {

class WatchdogDuringWait {
public:
    WatchdogDuringWait() {
        const uint8_t a = WDT_REGS->WDT_CTRLA;
        // Always-On mode runs the WDT whatever ENABLE says (23.6.8.1), and
        // both bits come from the User Row at power-on (23.6.2.2).
        on_ = (a & (WDT_CTRLA_ENABLE_Msk | WDT_CTRLA_ALWAYSON_Msk)) != 0u;
        refused_ = on_ && (a & WDT_CTRLA_WEN_Msk) != 0u;
    }

    /// Whether the wait may not wait at all: the WDT runs in Window mode.
    bool refused() const { return refused_; }

    /// One poll's worth: a Normal-mode WDT cleared once its last clear
    /// has synchronized. False when the wait may not go on.
    bool serve() {
        if (refused_) {
            return false;
        }
        if (on_ && (WDT_REGS->WDT_SYNCBUSY & WDT_SYNCBUSY_CLEAR_Msk) == 0u) {
            WDT_REGS->WDT_CLEAR = WDT_CLEAR_CLEAR_KEY_Val;
        }
        return true;
    }

private:
    bool on_ = false;
    bool refused_ = false;
};

} // namespace brio
