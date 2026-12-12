/*
 * watchdog_wait.hpp
 *
 * What a bounded wait for a clock source does about a watchdog that runs
 * meanwhile. A crystal or a clock that never starts makes the HSE's wait
 * long, and a watchdog running through it resets the part inside the
 * wait, before the caller's fallback, at every boot. The wait that may
 * meet one - the HSE's in Clock::init(), the one external source this
 * stratum starts - builds a WatchdogDuringWait at its start and calls its
 * serve() at every poll. Main context, like the waits; it masks nothing
 * and waits for nothing. The two watchdogs' register views live here
 * too, for the wait's sake (the watchdogs' own verbs are
 * ch32v00x/reset.hpp's).
 *
 * The two watchdogs of this family (RM ch. 4 and ch. 5), and the rule for
 * each - a kick where a kick is always safe, none where it is not:
 *  - the independent watchdog has no window (4.3: CTLR, PSCR, RLDR and
 *    STATR, no window register), so a refresh - 0xAAAA in CTLR, which
 *    reloads RLDR into the counter (4.2.1) - is never early. serve()
 *    writes it at every poll: a running one is served whatever its
 *    period, a stopped one is left as it was
 *    (only 0xCCCC starts it). That covers the watchdog the IWDG_SW user
 *    option starts at every boot and one a program armed, alike: neither
 *    can be stopped, and no bit says it runs.
 *  - the window watchdog has a window: a refresh is legal only while the
 *    counter is at or below W and above 0x3F, and its time-out is the
 *    counter falling from 0x40 to 0x3F (5.2.1). It runs once WDGA is set, by
 *    software alone, behind its clock gate (RCC_PB1PCENR.WWDGEN; with it
 *    closed the registers read as nothing, ch32v00x/reset.hpp), so a
 *    closed gate reads as a stopped one here. When it runs with W = 0x7F
 *    every refresh is in the window, so serve() refreshes it (T =
 *    0x7F; WDGA, written 0, stays set) and the program finds a window as
 *    open as it left it. With W under 0x7F a refresh from here could land
 *    before a later one of the program's that its own schedule puts
 *    early, so serve() refreshes nothing and ends the wait instead once
 *    the counter has fallen half the way from where the wait found it to
 *    0x40: the counter is its own clock, so the program gets the other
 *    half to serve its window, whatever the bus clock is.
 */

#pragma once

#include <stdint.h>

#include "ch32v00x/device.hpp"

namespace brio {

struct IwdgRegs {
    volatile uint16_t CTLR;   ///< 0x00 the key register, write-only
    uint16_t RESERVED0;
    volatile uint16_t PSCR;   ///< 0x04
    uint16_t RESERVED1;
    volatile uint16_t RLDR;   ///< 0x08
    uint16_t RESERVED2;
    volatile uint16_t STATR;  ///< 0x0c
    uint16_t RESERVED3;
};

inline IwdgRegs* iwdg() { return reinterpret_cast<IwdgRegs*>(pb1_base + 0x3000); }

struct WwdgRegs {
    volatile uint16_t CTLR;   ///< 0x00 WDGA + T[6:0]
    uint16_t RESERVED0;
    volatile uint16_t CFGR;   ///< 0x04 EWI, WDGTB, W[6:0]
    uint16_t RESERVED1;
    volatile uint16_t STATR;  ///< 0x08 EWIF
    uint16_t RESERVED2;
};

inline WwdgRegs* wwdg() { return reinterpret_cast<WwdgRegs*>(pb1_base + 0x2C00); }

inline constexpr uint16_t wwdg_wdga = 1u << 7;

class WatchdogDuringWait {
public:
    WatchdogDuringWait() {
        wwdg_ = (rcc()->PB1PCENR & rcc_pb1_wwdg) != 0u && (wwdg()->CTLR & wwdg_wdga) != 0u;
        if (wwdg_) {
            open_ = (wwdg()->CFGR & 0x7Fu) == 0x7Fu;
            const uint8_t t = static_cast<uint8_t>(wwdg()->CTLR & 0x7Fu);
            floor_ = t > 0x40u ? static_cast<uint8_t>(0x40u + (t - 0x40u) / 2u) : 0x40u;
        }
    }

    /// Whether the wait may not wait at all: never on this family (the
    /// independent watchdog has no window to refuse for).
    static constexpr bool refused() { return false; }

    /// One poll's worth: the independent watchdog refreshed, the window
    /// one refreshed where its window is open. False once a windowed one
    /// has fallen to the mark the wait ends at.
    bool serve() {
        iwdg()->CTLR = 0xAAAAu;
        if (wwdg_) {
            if (open_) {
                wwdg()->CTLR = 0x7Fu;
            } else if (static_cast<uint8_t>(wwdg()->CTLR & 0x7Fu) <= floor_) {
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
