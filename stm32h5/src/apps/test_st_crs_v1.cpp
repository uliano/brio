// test_st_crs_v1 (stm32h5) - the suite of ST's clock recovery system,
// version 1, on an STM32H5.
//
// The letters, what each judges and why no verdict depends on this chip are
// test/st/crs_v1_suite.hpp; the driver under test is brio/st/crs_v1.hpp
// through this family's table (brio/stm32h5/crs.hpp). This file states the
// reference, the board's LSE crystal over 32, which is 1024 Hz, and the
// oscillator's bounds. The clock, the counter and the console are the family's
// desk (test/st/desk_stm32h5.hpp).
//
// NOTHING TO WIRE, and no USB host is needed: what is on the USB port is not
// looked at.
//
// build: boards = h562rg,h562vg,h523ce
// build: monitor_speed = 115200

#include <stdint.h>

#include "../../../test/st/desk_stm32h5.hpp"
#include "../../../test/st/crs_v1_suite.hpp"
#include "stm32h5/crs.hpp"

namespace {

using namespace brio;

struct Desk : Stm32h5Desk {
    using Chip = Stm32h5Crs;

    static_assert(board::has_lse_crystal);
    static constexpr CrsSync source = CrsSync::lse;
    static constexpr uint32_t source_hz = board::lse_hz;
    static constexpr uint8_t source_divider = 5;
    static bool start_source() {
        return Rcc::lse_enable(LseDrive::medium_high) && within_ms<4000>([] { return Rcc::lse_ready(); });
    }

    static bool oscillator(bool on) {
        Rcc::hsi48_enable(on);
        return on ? Rcc::hsi48_wait_ready() : within_ms<1>([] { return !Rcc::hsi48_ready(); });
    }
    /// +-1 % at 30 C and -4.5..+4 % over temperature, 32 steps covering
    /// 4.70 % at least (DS14258 table 44, DS14540 table 42).
    static constexpr uint32_t oscillator_ppm = 55'000;
    static constexpr uint32_t step_min_ppm = 1468;
    /// The crystals', the HSE's and the LSE's.
    static constexpr uint32_t hclk_ppm = 200;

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

extern "C" void USART1_IRQHandler() { (void)Desk::Console::isr(); }
extern "C" void SysTick_Handler() { brio::Ticker::tick(); }

int main() {
    Desk::begin("test_st_crs_v1 - ST's clock recovery system, version 1, on an STM32H5");
    Suite::letters();
    Desk::serve();
}
