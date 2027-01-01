// test_st_rtc_v2 (stm32g4) - the suite of ST's real-time clock, version 3, and of its TAMP,
// on an STM32G4.
//
// The letters, what each judges and why no verdict depends on this chip are
// test/st/rtc_v2_suite.hpp; the drivers under test are brio/st/rtc_v2.hpp and
// brio/st/tamp_g0.hpp,
// through this family's table (brio/stm32g4/rtc.hpp). This file states how the
// domain is opened, the pads and the vectors; the clock, the counter and the
// console are the family's desk (test/st/desk_stm32g4.hpp).
//
// NO WIRE. The RTC runs on the board's 32.768 kHz crystal, which the first
// letter starts (up to 4 s) and which is left running. Letter o drives
// PB2, a free pad, with RTC_OUT2. PC13, TAMP_IN1, is held by its own pull-up
// and never driven: the key there stays untouched while the suite runs.
//
// WHAT IT COSTS THE BOARD. A domain that ran on another clock than the
// crystal is reset by the first letter, its calendar and its backup registers
// with it. Otherwise the calendar comes back late by the suite's length and
// the backup registers as they were.
//
// build: boards = g474ce
// build: monitor_speed = 115200

#include <stdint.h>

#include "../../../test/st/desk_stm32g4.hpp"
#include "../../../test/st/nets_stm32g4.hpp"
#include "../../../test/st/rtc_v2_suite.hpp"
#include "stm32g4/rtc.hpp"

namespace {

using namespace brio;

struct Desk : Stm32g4Desk {
    using Chip = Stm32g4Rtc;
    static constexpr uint32_t rtcclk_hz = 32768;

    /// The domain open on the LSE, whatever stood before: a domain that ran on
    /// another clock is reset, the one way to change it. The crystal gets 4 s.
    static bool open() {
        RtcDomain::unlock(true);
        const RtcClockSource now = RtcDomain::selected();
        if (now != RtcClockSource::lse && now != RtcClockSource::none) {
            RtcDomain::reset();
        }
        if (!Rcc::lse_ready()) {
            Rcc::lse_enable(LseDrive::medium_high);
        }
        const uint32_t t0 = cycles();
        while (!Rcc::lse_ready()) {
            if (cycles() - t0 > 4u * Clock::hz) {
                return false;
            }
        }
        return RtcDomain::open(RtcClockSource::lse);
    }
    static void gate(bool on) { RtcDomain::unlock(on); }

    /// TAMP_IN1. It idles high through its own pull-up, whatever hangs there.
    static constexpr uint8_t tamper_index = 1;
    static constexpr PinSel tamper_pad{'C', 13};
    static constexpr PinPull pull_up = PinPull::up;

    /// RTC_OUT2 on PB2, AF0, whose level the pad's own input shows.
    using Out = Nets::PinOf<Nets::bare('B', 2)>;
    static void out_route(bool on) {
        if (on) {
            Out::function(PinFunction::af0);
            (void)RtcV2<Chip>::output2(true);
        } else {
            (void)RtcV2<Chip>::output2(false);
            Out::release();
        }
    }
    static bool out_level() { return Out::read(); }
};

using Suite = RtcV2Suite<Desk>;

} // namespace

extern "C" void RTC_Alarm_IRQHandler() { Suite::alarm_isr(); }
extern "C" void RTC_WKUP_IRQHandler() { Suite::wakeup_isr(); }
extern "C" void RTC_TAMP_LSECSS_IRQHandler() { Suite::stamp_isr(); }
extern "C" void USART2_IRQHandler() { (void)Desk::Console::isr(); }
extern "C" void SysTick_Handler() { brio::Ticker::tick(); }

int main() {
    Desk::begin("test_st_rtc_v2 - ST's RTC, version 3, and TAMP, on an STM32G4");
    Suite::letters();
    Desk::serve();
}
