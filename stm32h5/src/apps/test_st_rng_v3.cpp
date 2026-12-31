// test_st_rng_v3 (stm32h5) - the suite of ST's random number generator,
// version 3, on an STM32H5.
//
// The letters, what each judges and why no verdict depends on this chip are
// test/st/rng_v3_suite.hpp; the driver under test is brio/st/rng_v3.hpp
// through this family's table (brio/stm32h5/rng.hpp). This file states the
// two sampling clocks: the HSI48, whose tolerance bounds the rate, and the
// LSI, which is under the monitor's bar at any HCLK above 1 MHz. The clock,
// the counter and the console are the family's desk
// (test/st/desk_stm32h5.hpp).
//
// NOTHING TO WIRE.
//
// build: boards = h562rg,h562vg,h523ce
// build: monitor_speed = 115200

#include <stdint.h>

#include "../../../test/st/desk_stm32h5.hpp"
#include "../../../test/st/rng_v3_suite.hpp"
#include "stm32h5/rng.hpp"

namespace {

using namespace brio;

struct Desk : Stm32h5Desk {
    using Chip = Stm32h5Rng;

    static constexpr uint32_t rng_hz = rng_hsi48_hz;
    /// 48.5 MHz at most as calibrated at 30 C, and 4 % more over temperature
    /// (DS14258 table 44): 5.1 %.
    static constexpr uint32_t rng_tolerance = 51;

    static void slow_clock(bool on) {
        if (on) {
            Rcc::lsi_enable(true);
            const uint32_t t0 = cycles();
            while (!Rcc::lsi_ready() && cycles() - t0 < Clock::hz / 500u) {   // 2 ms
            }
        }
        (void)Chip::kernel_clock(on ? RngClock::lsi : RngClock::hsi48);
    }
};
using Suite = RngV3Suite<Desk>;

} // namespace

extern "C" void USART1_IRQHandler() { (void)Desk::Console::isr(); }
extern "C" void RNG_IRQHandler() { Suite::isr(); }
extern "C" void SysTick_Handler() { brio::Ticker::tick(); }

int main() {
    Desk::begin("test_st_rng_v3 - ST's random number generator, version 3, on an STM32H5");
    Suite::letters();
    Desk::serve();
}
