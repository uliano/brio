// test_st_rtc_v2 (stm32h5) - the suite of ST's real-time clock, version 3, and of its TAMP,
// on an STM32H5.
//
// The letters, what each judges and why no verdict depends on this chip are
// test/st/rtc_v2_suite.hpp; the drivers under test are brio/st/rtc_v2.hpp and
// brio/st/tamp_g0.hpp,
// through this family's table (brio/stm32h5/rtc.hpp). This file states how the
// domain is opened, the pads and the vectors; the clock, the counter and the
// console are the family's desk (test/st/desk_stm32h5.hpp).
//
// NO WIRE. The RTC runs on the board's 32.768 kHz crystal, which the first
// letter starts (up to 4 s) and which is left running. Letter o drives
// PB2 with RTC_OUT2 - the LED of the STM32H562 boards, a free pad on the
// STM32H523's - and releases it. PC13, the key or the LED, is left alone: the
// crystal minds it (ES0565 2.2.1, ES0621 2.2.1).
//
// WHAT IT COSTS THE BOARD. A domain that ran on another clock than the
// crystal is reset by the first letter, its calendar and its backup registers
// with it. Otherwise the calendar comes back late by the suite's length and
// the backup registers as they were. The letters that raise a tamper also
// erase SRAM2 and the instruction cache's content (RM0481 table 569): this
// image keeps nothing in SRAM2.
//
// build: boards = h562rg,h562vg,h523ce
// build: monitor_speed = 115200

#include <stdint.h>

#include "../../../test/st/desk_stm32h5.hpp"
#include "../../../test/st/rtc_v2_suite.hpp"
#include "stm32h5/rtc.hpp"

namespace {

using namespace brio;

struct Desk : Stm32h5Desk {
    using Chip = Stm32h5Rtc;
    static constexpr uint32_t rtcclk_hz = 32768;

    /// The domain open on the LSE, whatever stood before: a domain that ran on
    /// another clock is reset, the one way to change it. The crystal gets 4 s.
    static bool open() {
        RtcDomain::unlock(true);
        RtcDomain::apb_clock(true);
        Rcc::ahb1_clock(RCC_AHB1ENR_RAMCFGEN, true);   // for erasing()
        const RtcClockSource now = RtcDomain::selected();
        if (now != RtcClockSource::lse && now != RtcClockSource::none && !RtcDomain::reset()) {
            return false;
        }
        if (!Rcc::lse_enabled()) {
            (void)Rcc::lse_enable(LseDrive::medium_high);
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

    /// RTC_OUT2 on PB2, AF0, whose level the pad's own input shows.
    using Out = Pin<'B', 2>;
    static void out_route(bool on) {
        if (on) {
            Out::function(PinFunction::af0);
            (void)RtcV2<Chip>::output2(true, true);
        } else {
            (void)RtcV2<Chip>::output2(false);
            Out::release();
        }
    }
    static bool out_level() { return Out::read(); }

    /// SRAM2's erase, which a tamper and Tamp::erase() start.
    static bool erasing() { return RtcDomain::sram2_erasing(); }
};

using Suite = RtcV2Suite<Desk>;

} // namespace

extern "C" void RTC_IRQHandler() { Suite::isr(); }
extern "C" void TAMP_IRQHandler() { Suite::tamp_isr(); }
extern "C" void USART1_IRQHandler() { (void)Desk::Console::isr(); }
extern "C" void SysTick_Handler() { brio::Ticker::tick(); }

int main() {
    Desk::begin("test_st_rtc_v2 - ST's RTC, version 3, and TAMP, on an STM32H5");
    Suite::letters();
    Desk::serve();
}
