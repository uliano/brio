/*
 * pwr.hpp
 *
 * The parts of the STM32G4's power controller (RM0440 ch. 6) this stratum
 * drives today: the core voltage range a rate needs, the write access to
 * the backup domain the LSE lives in, and the USB Type-C dead-battery
 * pull-downs on two pads. A program meets the first through the clock
 * task (stm32g4/clock.hpp), which moves the range around a rate change;
 * the second through Rcc::lse_enable(); the third through
 * ucpd_dead_battery() in stm32g4/pin.hpp. Main-context setup verbs: none
 * masks interrupts, and the one wait (VOSF) is bounded.
 *
 * THE CORE VOLTAGE (6.1.5). Range 1 runs up to 150 MHz in its normal mode
 * (1.2 V, the reset state: PWR_CR1.VOS = 01, PWR_CR5.R1MODE = 1) and up to
 * 170 MHz in its boost mode (1.28 V, R1MODE = 0); range 2 (1.0 V, VOS =
 * 10) up to 26 MHz, with no flash write or erase. R1MODE is reset by a
 * power-on alone (6.4.22), so a warm reset may find boost on; the clock
 * task writes the mode its rate needs every time. Going up to range 1 from
 * range 2 waits for VOSF to clear (PWR_SR2) before the flash latency
 * moves; each sequence of 6.1.5 is the clock task's, step by step.
 *
 * The PWR's registers need its bus clock (RCC_APB1ENR1.PWREN, off at
 * reset, 7.4.17): every verb opens it and leaves it open.
 */
#pragma once

#include <stdint.h>

#include "stm32g4xx.h"

#include "stm32g4/device_tables.hpp"
#include "stm32g4/flash.hpp"

namespace brio {

struct Pwr {
    Pwr() = delete;

    /// The PWR's bus clock (7.4.17), with the read-back that makes the
    /// next PWR access see it on.
    static void clock_on() {
        RCC->APB1ENR1 |= RCC_APB1ENR1_PWREN;
        (void)RCC->APB1ENR1;
    }

    /// Range 1 or range 2 (VOS); on the way to range 1, VOSF is awaited
    /// for a bounded number of reads. False when it does not clear.
    static bool range(PowerRegime r) {
        clock_on();
        const uint32_t vos = r == PowerRegime::range2 ? (2u << PWR_CR1_VOS_Pos) : (1u << PWR_CR1_VOS_Pos);
        PWR->CR1 = (PWR->CR1 & ~PWR_CR1_VOS) | vos;
        if (r == PowerRegime::range2) {
            return true;
        }
        for (uint32_t i = 0; i < 100'000u; ++i) {
            if ((PWR->SR2 & PWR_SR2_VOSF) == 0u) {
                return true;
            }
        }
        return false;
    }

    /// Range 1's boost mode on (R1MODE = 0) or off (R1MODE = 1).
    static void boost(bool on) {
        clock_on();
        if (on) {
            PWR->CR5 &= ~PWR_CR5_R1MODE;
        } else {
            PWR->CR5 |= PWR_CR5_R1MODE;
        }
    }

    /// The range the registers hold now.
    static PowerRegime regime() {
        clock_on();
        if ((PWR->CR1 & PWR_CR1_VOS) == (2u << PWR_CR1_VOS_Pos)) {
            return PowerRegime::range2;
        }
        return (PWR->CR5 & PWR_CR5_R1MODE) == 0u ? PowerRegime::range1_boost : PowerRegime::range1;
    }

    /// Write access to the backup domain (PWR_CR1.DBP, 6.4.1): RCC_BDCR,
    /// the RTC and the backup registers are read-only until it is set.
    static void backup_access(bool on) {
        clock_on();
        if (on) {
            PWR->CR1 |= PWR_CR1_DBP;
        } else {
            PWR->CR1 &= ~PWR_CR1_DBP;
        }
    }
};

} // namespace brio
