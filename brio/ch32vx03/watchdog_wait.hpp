/*
 * watchdog_wait.hpp
 *
 * What a bounded wait for a clock source does about a watchdog that runs
 * meanwhile. A crystal or a clock that never starts makes the HSE's and
 * the LSE's waits long - the LSE's is seconds - and a watchdog running
 * through them resets the part inside the wait, before the caller's
 * fallback, at every boot. The waits that may meet one (Rcc::hse_start(),
 * RtcDomain::lse_wait_ready()) build a WatchdogDuringWait at their start
 * and call its serve() at every poll. Main context, like the waits; it
 * masks nothing and waits for nothing. The two watchdogs' register views
 * live here too, for the waits' sake (the watchdogs' own verbs are
 * ch32vx03/watchdog.hpp).
 *
 * The two watchdogs of this family (RM ch. 7 and ch. 8), and the rule for
 * each - a kick where a kick is always safe, none where it is not:
 *  - the independent watchdog has no window (table 7-1: CTLR, PSCR, RLDR,
 *    STATR), so a refresh - 0xAAAA in CTLR, which reloads RLDR into the
 *    counter - is never early. serve() writes it at every poll: a running
 *    one is served whatever its period, a stopped one is left as it was
 *    (only 0xCCCC starts it). That covers the watchdog the IWDG_SW user
 *    option starts at every boot and one a program armed, alike: neither
 *    can be stopped, and no bit says it runs.
 *  - the window watchdog has a window: a refresh is legal only while the
 *    counter is at or below W and above 0x3F, and its time-out is the
 *    counter falling from 0x40 to 0x3F (8.2). It runs once WDGA is set, by
 *    software alone, and with its clock gate closed CTLR reads its reset
 *    value, WDGA clear (measured, ch32vx03/watchdog.hpp). When it runs with W =
 *    0x7F every refresh is in the window, so serve() refreshes it (T =
 *    0x7F; WDGA, written 0, stays set) and the program finds a window as
 *    open as it left it. With W under 0x7F a refresh from here could land
 *    before a later one of the program's that its own schedule puts
 *    early, so serve() refreshes nothing and ends the wait instead once
 *    the counter has fallen half the way from where the wait found it to
 *    0x40: the counter is its own clock, so the program gets the other
 *    half to serve its window, whatever PCLK1 is.
 */

#pragma once

#include <stdint.h>

#include "ch32vx03/device.hpp"

namespace brio {

/// Table 7-1: four sixteen-bit registers, on a four-byte stride.
struct IwdgRegs {
    volatile uint16_t CTLR;    uint16_t RESERVED0;   ///< 0x00 the key, write-only
    volatile uint16_t PSCR;    uint16_t RESERVED1;   ///< 0x04 the prescaler
    volatile uint16_t RLDR;    uint16_t RESERVED2;   ///< 0x08 the reload value
    volatile uint16_t STATR;   uint16_t RESERVED3;   ///< 0x0c PVU and RVU, read-only
};

inline IwdgRegs* iwdg_regs() { return reinterpret_cast<IwdgRegs*>(pb1_base + 0x3000); }

/// Table 8-1: three sixteen-bit registers on a four-byte stride.
struct WwdgRegs {
    volatile uint16_t CTLR;   uint16_t RESERVED0;   ///< 0x00 WDGA and the counter
    volatile uint16_t CFGR;   uint16_t RESERVED1;   ///< 0x04 EWI, WDGTB, the window
    volatile uint16_t STATR;  uint16_t RESERVED2;   ///< 0x08 EWIF, write zero to clear
};

inline WwdgRegs* wwdg_regs() { return reinterpret_cast<WwdgRegs*>(pb1_base + 0x2c00); }

inline constexpr uint16_t wwdg_t_mask   = 0x7Fu;      ///< CTLR's counter
inline constexpr uint16_t wwdg_wdga     = 1u << 7;    ///< CTLR's activation bit
inline constexpr uint16_t wwdg_w_mask   = 0x7Fu;      ///< CFGR's window

class WatchdogDuringWait {
public:
    WatchdogDuringWait() {
        const uint16_t ctlr = wwdg_regs()->CTLR;
        wwdg_ = (ctlr & wwdg_wdga) != 0u;
        if (wwdg_) {
            open_ = (wwdg_regs()->CFGR & wwdg_w_mask) == wwdg_w_mask;
            const uint8_t t = static_cast<uint8_t>(ctlr & wwdg_t_mask);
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
        iwdg_regs()->CTLR = 0xAAAAu;
        if (wwdg_) {
            if (open_) {
                wwdg_regs()->CTLR = wwdg_t_mask;
            } else if (static_cast<uint8_t>(wwdg_regs()->CTLR & wwdg_t_mask) <= floor_) {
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
