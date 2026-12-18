/*
 * pwr.hpp
 *
 * The parts of the STM32G4's power controller (RM0440 ch. 6) this stratum
 * drives today: the core voltage range a rate needs, the write access to
 * the backup domain the LSE lives in, and the USB Type-C dead-battery
 * pull-downs on two pads. A program meets the first through the clock
 * task (stm32g4/clock.hpp), which moves the range around a rate change;
 * the second through Rcc::lse_enable(); the third through the pin
 * verbs of stm32g4/pin.hpp, which release them when they configure PB4
 * or PB6, and its ucpd_dead_battery(). Main-context setup verbs: none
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

/// The polls a bounded wait makes so that it lasts at least `us`
/// microseconds at `hclk`, one poll costing at least `poll_cycles` cycles
/// (each wait's own figure, read in the release listing): us x (hclk /
/// 1 MHz) / poll_cycles, plus one. At a slower HCLK the same count lasts
/// longer, never shorter.
constexpr uint32_t ready_polls(uint32_t us, uint32_t hclk, uint32_t poll_cycles) {
    return us * (hclk / 1'000'000u) / poll_cycles + 1u;
}

struct Pwr {
    Pwr() = delete;

    /// The PWR's bus clock (7.4.17), with the read-back that makes the
    /// next PWR access see it on.
    static void clock_on() {
        RCC->APB1ENR1 |= RCC_APB1ENR1_PWREN;
        (void)RCC->APB1ENR1;
    }

    /// VOSF's bound: DS12288 table 37's tVOST, "regulator transition time
    /// from Range 2 to Range 1 or Range 1 to Range 2", 40 us at most,
    /// doubled.
    static constexpr uint32_t vos_us = 80u;
    /// The fewest cycles one poll of range()'s VOSF loop takes: its five
    /// instructions in the release listing (the PWR_SR2 load, the test,
    /// the exit branch not taken, the count and the taken branch back),
    /// at least one cycle each, the load two and the taken branch two: 7.
    /// At most 10: the taken branch's refill at its worst (+2) and a wait
    /// state on the bus (+1).
    static constexpr uint32_t vos_poll_cycles = 7u;
    static constexpr uint32_t vos_poll_cycles_max = 10u;

    /// Range 1 or range 2 (VOS); on the way to range 1, VOSF is awaited
    /// for at least vos_us at `hclk` - the clock task's sequence waits at
    /// the HSI16's 16 MHz, the default. False when it does not clear.
    template <uint32_t hclk = 16'000'000u>
    static bool range(PowerRegime r) {
        clock_on();
        const uint32_t vos = r == PowerRegime::range2 ? (2u << PWR_CR1_VOS_Pos) : (1u << PWR_CR1_VOS_Pos);
        PWR->CR1 = (PWR->CR1 & ~PWR_CR1_VOS) | vos;
        if (r == PowerRegime::range2) {
            return true;
        }
        constexpr uint32_t polls = ready_polls(vos_us, hclk, vos_poll_cycles);
        for (uint32_t i = 0; i < polls; ++i) {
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
