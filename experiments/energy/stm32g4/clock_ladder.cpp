// clock_ladder - the supply current of an STM32G474 against its clock, read
// by an ammeter in the place of a Nucleo board's IDD jumper, which feeds the
// microcontroller alone (see ../README.md for the experiment this belongs to;
// ../ladder_meter.py is the host's half). The commands are those of
// ../stm32h5/clock_ladder.cpp, whose header says what each one holds; the
// body is shared, ../clock_ladder_stm32.hpp. What is this chip's:
//
//   the rates      170 MHz in range 1 boost, 150, 128 and 64 in range 1, all
//                  on the PLL; 26 MHz on the PLL and 16 on the HSI16 in range
//                  2, the lower voltage. The PLL runs from the HSI16
//   STOP [0|1]     Stop 0 (the main regulator) or Stop 1 (the low-power one)
//   DUTY ... 0     its Stop is Stop 1
//   GATE <0|1>     1: in Sleep the clocks of the flash, the SRAMs, the ports
//                  and every peripheral but the console's stop too
//
// REGISTERS IN A PROGRAM. brio's STM32G4 stratum has no RTC, no Stop and no
// Standby, so this file writes the few it needs, from RM0440: the wake-up
// timer on the LSE crystal and its EXTI line 20 (6.3.10, 37.3.8), the entry
// of the three modes (6.3.6 to 6.3.8), the clocks kept in Sleep. They serve
// this measurement and are no driver.
//
// THE BOARD is a NUCLEO-G474RE. The image is the STM32G474CE's, the same die
// in 48 pins: of its pads this program uses PA2 and PA3, the ST-LINK's serial
// port there, and the crystal's PC14 and PC15.
//
// build: boards = g474ce
// build: monitor_speed = 115200

#include <stdint.h>

#include "kernel/event_queue.hpp"
#include "kernel/fsm.hpp"
#include "kernel/tenuto.hpp"
#include "kernel/time.hpp"
#include "kernel/time_event.hpp"
#include "stm32g4/clock.hpp"
#include "stm32g4/delay.hpp"
#include "stm32g4/dwt.hpp"
#include "stm32g4/nvic.hpp"
#include "stm32g4/platform.hpp"
#include "stm32g4/pwr.hpp"
#include "stm32g4/ticker.hpp"
#include "stm32g4/usart.hpp"
#include "util/crc.hpp"
#include "util/line_reader.hpp"
#include "util/power.hpp"
#include "util/print.hpp"
#include "util/proto/line_parser.hpp"

namespace {

using Serial = brio::Uart<2, brio::UartPins{.tx = {'A', 2, brio::PinFunction::af7},
                                            .rx = {'A', 3, brio::PinFunction::af7}}>;

template <uint32_t hz, brio::PowerRegime regime = brio::PowerRegime::range1>
using Pll = brio::Clock<brio::ClockSource::pll_hsi, hz, regime>;

using SysClock = brio::DynamicClock<
    brio::Rates<Pll<170'000'000, brio::PowerRegime::range1_boost>, Pll<150'000'000>, Pll<128'000'000>,
                Pll<64'000'000>, Pll<26'000'000, brio::PowerRegime::range2>,
                brio::Clock<brio::ClockSource::hsi, 16'000'000, brio::PowerRegime::range2>>,
    brio::Ticker, Serial>;
using P = brio::Managed<brio::Stm32g4Platform<>, SysClock>;
using Pm = brio::RateManager<P>;

constexpr SysClock clock;
constexpr Serial serial;
constexpr uint32_t console_baud = 115200;
constexpr uint32_t full_hz = 170'000'000;
constexpr uint32_t mega = 1'000'000u;
constexpr uint32_t wake_hz = 2048u;         // the LSE over 16, the wake-up timer's clock
constexpr uint32_t periods_per_second = 8u;

constexpr const char* board_name = "g474re";
constexpr const char* rates_refusal = "refused: the rates are 170, 150, 128, 64, 26 and 16 MHz";
constexpr uint32_t shallow_stop = 0;
constexpr uint32_t deep_stop = 1;

// ---- the low-power modes (RM0440 6.3.3, 6.4.1) ------------------------------

constexpr uint32_t lpms_stop0 = 0u;
constexpr uint32_t lpms_stop1 = 1u;
constexpr uint32_t lpms_standby = 3u;

/// What the next WFI enters: the mode's code, then SLEEPDEEP.
void arm_mode(uint32_t lpms) {
    PWR->CR1 = (PWR->CR1 & ~PWR_CR1_LPMS) | (lpms << PWR_CR1_LPMS_Pos);
    SCB->SCR |= SCB_SCR_SLEEPDEEP_Msk;
}

/// A Stop around the WFIs between arm() and disarm(). The tick is paused, so
/// that none is pending at the entry, which would refuse it.
struct Stop {
    static bool arm(brio::SleepDepth depth) {
        brio::Ticker::pause();
        SysClock::stop_armed();
        arm_mode(depth == brio::SleepDepth::deep ? lpms_stop1 : lpms_stop0);
        return true;
    }
    static void disarm() {
        SCB->SCR &= ~SCB_SCR_SLEEPDEEP_Msk;
        (void)SysClock::restore();   // the wake left the core on the HSI16
        brio::Ticker::resume();
    }
};

void enter_standby() {
    PWR->SCR = PWR_SCR_CSBF | PWR_SCR_CWUF;   // a wake-up flag standing refuses the entry
    arm_mode(lpms_standby);
    __DSB();
    __WFI();
    __ISB();
    SCB->SCR &= ~SCB_SCR_SLEEPDEEP_Msk;
}

bool boot_after_standby() {
    DBGMCU->CR = 0u;   // a probe sets its bits at every attach and they outlive a reset
    brio::Pwr::clock_on();
    const bool was = (PWR->SR1 & PWR_SR1_SBF) != 0u;
    PWR->SCR = PWR_SCR_CSBF | PWR_SCR_CWUF;
    return was;
}

bool debug_in_stop() { return (DBGMCU->CR & DBGMCU_CR_DBG_STOP) != 0u; }

// ---- the RTC's wake-up timer (RM0440 37.3.8, 37.6) --------------------------

void rtc_unlock(bool on) {
    if (on) {
        RTC->WPR = 0xCAu;
        RTC->WPR = 0x53u;
    } else {
        RTC->WPR = 0xFFu;
    }
}

/// Three LSE periods, rounded up: how long the timer is kept off before it is
/// set again. WUTWF alone does not say it (37.3.8 asks to poll it): it reads
/// 1 while the timer runs. Set again 1 us later, the timer counts but the
/// next Stop or Standby is not entered: the chip stays in Sleep, at its
/// current, until the timer expires. With this wait each is entered at once.
constexpr uint32_t off_us = 100;

/// An interrupt every `counts` of the LSE over 16. False when the timer does
/// not let its reload be written.
bool wake_every(uint32_t counts) {
    rtc_unlock(true);
    RTC->CR = RTC->CR & ~(RTC_CR_WUTE | RTC_CR_WUTIE);
    const bool off = brio::delay_us(clock, off_us);
    uint32_t left = 1'000'000u;
    while ((RTC->ICSR & RTC_ICSR_WUTWF) == 0u && --left != 0u) {
    }
    RTC->WUTR = counts - 1u;
    RTC->SCR = RTC_SCR_CWUTF;
    RTC->CR = (RTC->CR & ~RTC_CR_WUCKSEL) | RTC_CR_WUTE | RTC_CR_WUTIE;   // WUCKSEL 0: over 16
    rtc_unlock(false);
    return off && left != 0u;
}

[[gnu::always_inline]] inline void wake_isr() {
    RTC->SCR = RTC_SCR_CWUTF;
    EXTI->PR1 = EXTI_PR1_PIF20;
}

struct Site {
    /// The LSE up, the RTC on it, its wake-up line open.
    static bool init() {
        brio::Rcc::lse_enable(brio::LseDrive::medium_high);   // opens the backup domain too
        uint32_t left = 100'000'000u;   // seconds at 170 MHz: the crystal may take two
        while (!brio::Rcc::lse_ready() && --left != 0u) {
        }
        if (left == 0u) {
            return false;
        }
        constexpr uint32_t on_lse = 1u << RCC_BDCR_RTCSEL_Pos;
        if ((RCC->BDCR & RCC_BDCR_RTCSEL) == 0u) {
            RCC->BDCR |= on_lse;
        }
        if ((RCC->BDCR & RCC_BDCR_RTCSEL) != on_lse) {
            return false;   // another source, which only a reset of the domain would change
        }
        RCC->BDCR |= RCC_BDCR_RTCEN;
        RCC->APB1ENR1 |= RCC_APB1ENR1_RTCAPBEN;
        (void)RCC->APB1ENR1;
        EXTI->RTSR1 |= EXTI_RTSR1_RT20;
        EXTI->IMR1 |= EXTI_IMR1_IM20;
        wake_isr();
        brio::Nvic::enable(RTC_WKUP_IRQn);
        return true;
    }
};

// ---- the rest of what the body asks -----------------------------------------

/// The sleep-mode enables say which clocks stay on in Sleep. APB1SMENR1
/// keeps the console's bit.
void sleep_clocks(bool all) {
    const uint32_t on = all ? 0xffff'ffffu : 0u;   // every bit that exists is set out of reset
    RCC->AHB1SMENR = on;
    RCC->AHB2SMENR = on;
    RCC->AHB3SMENR = on;
    RCC->APB1SMENR1 = on | RCC_APB1SMENR1_USART2SMEN;
    RCC->APB1SMENR2 = on;
    RCC->APB2SMENR = on;
}

void cycles_init() { (void)brio::CycleCounter::init(); }

uint32_t cycles_of(void (*f)()) {
    brio::disable_interrupts();
    const uint32_t t0 = brio::CycleCounter::now();
    f();
    const uint32_t cycles = brio::CycleCounter::now() - t0;
    brio::enable_interrupts();
    return cycles;
}

}  // namespace

#include "../clock_ladder_stm32.hpp"

extern "C" void USART2_IRQHandler() { on_console_interrupt(); }
extern "C" void SysTick_Handler() { brio::Ticker::tick(); }
extern "C" void RTC_WKUP_IRQHandler() { on_period(); }
