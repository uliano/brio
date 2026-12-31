// test_st_rtc_v2 (stm32f4) - the suite of ST's real-time clock, version 2,
// on an STM32F4.
//
// The letters, what each judges and why no verdict depends on this chip are
// test/st/rtc_v2_suite.hpp; the driver under test is brio/st/rtc_v2.hpp,
// through this family's table (brio/stm32f4/rtc.hpp). This file states how the
// domain is opened, the pads and the vectors; the clock, the counter and the
// console are the family's desk (test/st/desk_stm32f4.hpp).
//
// NO WIRE. The RTC runs on the board's 32.768 kHz crystal, which the first
// letter starts (up to 4 s) and which is left running. PC13,
// RTC_AF1, is held by its own pull-up in the tampers' letters, and driven by
// the RTC's output in letter o: an LED there flashes, a button stays
// untouched while the suite runs. The STM32F429I-DISC1
// has no crystal for the RTC and is not in the list.
//
// WHAT IT COSTS THE BOARD. A domain that ran on another clock than the
// crystal is reset by the first letter, its calendar and its backup registers
// with it. Otherwise the calendar comes back late by the suite's length and
// the backup registers as they were.
//
// build: boards = f446re,f411ce,f469ni
// build: monitor_speed = 115200

#include <stdint.h>

#include "../../../test/st/desk_stm32f4.hpp"
#include "../../../test/st/rtc_v2_suite.hpp"
#include "stm32f4/rtc.hpp"

namespace {

using namespace brio;

struct Desk : Stm32f4Desk {
    using Chip = Stm32f4Rtc;
    static constexpr uint32_t rtcclk_hz = 32768;

    /// The domain open on the LSE, whatever stood before: a domain that ran on
    /// another clock is reset, the one way to change it. The crystal gets 4 s.
    static bool open() {
        RtcDomain::pwr_bus_clock(true);
        RtcDomain::unlock(true);
        const RtcClockSource now = RtcDomain::selected();
        if (now != RtcClockSource::lse && now != RtcClockSource::none) {
            RtcDomain::reset();
        }
        if (!RtcDomain::lse_enabled()) {
            RtcDomain::lse_enable(true);
        }
        const uint32_t t0 = cycles();
        while (!RtcDomain::lse_ready()) {
            if (cycles() - t0 > 4u * Clock::hz) {
                return false;
            }
        }
        return RtcDomain::open(RtcClockSource::lse);
    }
    static void gate(bool on) { (void)RtcDomain::unlock(on); }

    /// TAMPER1. It idles high through its own pull-up, whatever hangs there.
    static constexpr uint8_t tamper_index = 1;
    static constexpr PinSel tamper_pad{'C', 13};
    static constexpr PinPull pull_up = PinPull::up;

    /// The same pad is the RTC's one output, which takes it whatever its GPIO
    /// says: an input shows the level.
    using Out = Pin<'C', 13>;
    static void out_route(bool on) {
        if (on) {
            Out::input(PinPull::none);
        } else {
            Out::release();
        }
    }
    static bool out_level() { return Out::read(); }
};

using Suite = RtcV2Suite<Desk>;

} // namespace

extern "C" void RTC_Alarm_IRQHandler() { Suite::alarm_isr(); }
extern "C" void RTC_WKUP_IRQHandler() { Suite::wakeup_isr(); }
extern "C" void TAMP_STAMP_IRQHandler() { Suite::stamp_isr(); }
#if defined(STM32F411xE)
extern "C" void USART1_IRQHandler() { (void)Desk::Console::isr(); }
#elif defined(STM32F469xx)
extern "C" void USART3_IRQHandler() { (void)Desk::Console::isr(); }
#else
extern "C" void USART2_IRQHandler() { (void)Desk::Console::isr(); }
#endif
extern "C" void SysTick_Handler() { brio::Ticker::tick(); }

int main() {
    Desk::begin("test_st_rtc_v2 - ST's RTC, version 2, on an STM32F4");
    Suite::letters();
    Desk::serve();
}
