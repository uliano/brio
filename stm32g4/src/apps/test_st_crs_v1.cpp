// test_st_crs_v1 (stm32g4) - the suite of ST's clock recovery system,
// version 1, on an STM32G4.
//
// The letters, what each judges and why no verdict depends on this chip are
// test/st/crs_v1_suite.hpp; the driver under test is brio/st/crs_v1.hpp
// through this family's table (brio/stm32g4/crs.hpp). This file states the
// reference, the board's LSE crystal over 32, which is 1024 Hz, and the
// oscillator's bounds. The clock, the counter and the console are the family's
// desk (test/st/desk_stm32g4.hpp).
//
// NOTHING TO WIRE, and no USB host is needed: what is on the USB port is not
// looked at.
//
// build: boards = g474ce
// build: monitor_speed = 115200

#include <stdint.h>

#include "../../../test/st/desk_stm32g4.hpp"
#include "../../../test/st/crs_v1_suite.hpp"
#include "stm32g4/crs.hpp"

namespace {

using namespace brio;

struct Desk : Stm32g4Desk {
    using Chip = Stm32g4Crs;

    static_assert(board::has_lse_crystal);
    static constexpr CrsSync source = CrsSync::lse;
    static constexpr uint32_t source_hz = board::lse_hz;
    static constexpr uint8_t source_divider = 5;
    static bool start_source() {
        Rcc::lse_enable(LseDrive::medium_high);
        return within_ms<4000>([] { return Rcc::lse_ready(); });
    }

    static bool oscillator(bool on) {
        Rcc::hsi48_enable(on);
        return on ? Rcc::hsi48_wait_ready() : within_ms<1>([] { return !Rcc::hsi48_ready(); });
    }
    /// +-4.5 % over the whole range, 32 steps covering 3 % at least (DS12288
    /// table 44).
    static constexpr uint32_t oscillator_ppm = 45'000;
    static constexpr uint32_t step_min_ppm = 937;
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

extern "C" void USART2_IRQHandler() { (void)Desk::Console::isr(); }
extern "C" void SysTick_Handler() { brio::Ticker::tick(); }

int main() {
    Desk::begin("test_st_crs_v1 - ST's clock recovery system, version 1, on an STM32G4");
    Suite::letters();
    Desk::serve();
}
