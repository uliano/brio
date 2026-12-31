// test_st_crs_v1 (stm32g0) - the suite of ST's clock recovery system,
// version 1, on an STM32G0B1.
//
// The letters, what each judges and why no verdict depends on this chip are
// test/st/crs_v1_suite.hpp; the driver under test is brio/st/crs_v1.hpp
// through this family's table (brio/stm32g0/crs.hpp). This file states the
// reference, the board's LSE crystal over 32, which is 1024 Hz, and the
// oscillator's bounds. The clock, the counter and the console are the family's
// desk (test/st/desk_stm32g0.hpp).
//
// NOTHING TO WIRE, and no USB host is needed: what is on the USB port is not
// looked at.
//
// build: boards = g0b1cb
// build: monitor_speed = 115200

#include <stdint.h>

#include "board.hpp"

#include "../../../test/st/desk_stm32g0.hpp"
#include "../../../test/st/crs_v1_suite.hpp"
#include "stm32g0/crs.hpp"
#include "stm32g0/rtc.hpp"

namespace {

using namespace brio;

struct Desk : Stm32g0Desk {
    using Chip = Stm32g0Crs;

    static_assert(board::has_lse_crystal);
    static constexpr CrsSync source = CrsSync::lse;
    static constexpr uint32_t source_hz = board::lse_hz;
    static constexpr uint8_t source_divider = 5;
    static bool start_source() {
        RtcDomain::pwr_bus_clock(true);
        RtcDomain::unlock(true);
        RtcDomain::lse_enable(true);
        return within_ms<4000>([] { return RtcDomain::lse_ready(); });
    }

    static bool oscillator(bool on) {
        Rcc::hsi48_enable(on);
        return on ? Rcc::hsi48_wait_ready() : within_ms<1>([] { return !Rcc::hsi48_ready(); });
    }
    /// +-4.5 % over the whole range, 64 steps covering 6 % at least (DS13560
    /// table 45).
    static constexpr uint32_t oscillator_ppm = 45'000;
    static constexpr uint32_t step_min_ppm = 937;
    /// The desk runs from the HSI16: 15.88 to 16.08 MHz at 30 C, and 2 % more
    /// over temperature (DS13560 table 44).
    static constexpr uint32_t hclk_ppm = 27'500;

private:
    template <uint32_t ms, typename Cond>
    static bool within_ms(Cond cond) {
        for (uint32_t i = 0; i < ms; ++i) {
            const uint32_t t0 = cycles();
            while (cycles() - t0 < Clock::hz / 1000u) {
                if (cond()) {
                    return true;
                }
            }
        }
        return false;
    }
};
using Suite = CrsV1Suite<Desk>;

} // namespace

extern "C" void BRIO_STM32G0_USART2_HANDLER() { (void)Desk::Console::isr(); }
extern "C" void SysTick_Handler() { brio::Ticker::tick(); }

int main() {
    Desk::begin("test_st_crs_v1 - ST's clock recovery system, version 1, on an STM32G0");
    Suite::letters();
    Desk::serve();
}
