// test_st_lptim_v1b (stm32g4) - the suite of ST's low-power timer, version
// 1b, on an STM32G4.
//
// The letters, what each judges and why no verdict depends on this chip are
// test/st/lptim_v1b_suite.hpp and test/st/lptim_suite_parts.hpp; the driver
// under test is brio/st/lptim_v1b.hpp through this family's table
// (brio/stm32g4/lptim.hpp). This file states the pads and the vectors; the
// clock, the counter and the console are the family's desk
// (test/st/desk_stm32g4.hpp). The family has one low-power timer, so what
// tells a second one from the first is not asked.
//
// NO WIRE. Every pad is walked by its own pull or read back on itself, so
// nothing else may drive it or pull it:
//
//   PB5 LPTIM1_IN1 (AF11)   PB7 LPTIM1_IN2 (AF11)   PB6 LPTIM1_ETR (AF11)
//   PB2 LPTIM1_OUT (AF1)
//
// PB7 is also an I2C line: its external pull-up, stronger than the pad's own
// pull-down, must be off the pad, or the encoder's letters fail. The
// 32.768 kHz crystal must be fitted. The console is the board's
// (boards/g474ce/board.hpp).
//
// build: boards = g474ce
// build: monitor_speed = 115200

#include <stdint.h>

#include <utility>

#include "../../../test/st/desk_stm32g4.hpp"
#include "../../../test/st/lptim_v1b_suite.hpp"
#include "stm32g4/lptim.hpp"

namespace {

using namespace brio;

struct Desk : Stm32g4Desk {
    using Chip = Stm32g4Lptim;

    static constexpr uint8_t timer = 1;
    static constexpr uint8_t other = 0;
    using Instances = std::integer_sequence<uint8_t, 1>;

    static constexpr PinSel in1{'B', 5, PinFunction::af11};
    static constexpr PinSel in2{'B', 7, PinFunction::af11};
    static constexpr PinSel etr{'B', 6, PinFunction::af11};
    static constexpr PinSel out{'B', 2, PinFunction::af1};
    static constexpr bool has_etr = true;
    static constexpr uint8_t etr_timer = 1;
    static constexpr PinPull pull_up = PinPull::up;
    static constexpr PinPull pull_down = PinPull::down;

    static constexpr LptimTrigger alarm = LptimTrigger::rtc_alarm_a;
    static constexpr LptimTrigger not_on_other = LptimTrigger::rtc_alarm_a;
    static constexpr LptimInput1 inner1 = LptimInput1::comp3_out;
    static constexpr LptimInput2 inner2 = LptimInput2::comp2_out;
    static constexpr uint32_t inner_word = 0x07;   // IN1's second comparator, IN2's first (RM0440 33.7.9)
    static constexpr LptimInput1 inner_not_on_other = LptimInput1::pad;

    static bool until(bool (*ready)(), uint32_t ms) {
        const uint32_t t0 = cycles();
        while (!ready()) {
            if (cycles() - t0 > ms * (Clock::hz / 1000u)) {
                return ready();
            }
        }
        return true;
    }
    /// The crystal takes some two seconds to start (Rcc::lse_enable()).
    static bool lse_up() {
        Rcc::lse_enable(LseDrive::medium_high);
        return until([] { return Rcc::lse_ready(); }, 4000);
    }
    static bool lsi_up() {
        Rcc::lsi_enable(true);
        return until([] { return Rcc::lsi_ready(); }, 2);
    }
    /// The board's clock may run from its crystal, this one stopped.
    static bool hsi16_up() {
        Rcc::hsi_enable();
        return until([] { return Rcc::hsi_ready(); }, 2);
    }
};

using Suite = LptimV1bSuite<Desk>;

} // namespace

extern "C" void LPTIM1_IRQHandler() { Suite::timer_isr(); }
extern "C" void USART2_IRQHandler() { (void)Desk::Console::isr(); }
extern "C" void SysTick_Handler() { brio::Ticker::tick(); }

int main() {
    Desk::begin("test_st_lptim_v1b - ST's low-power timer, version 1b, on an STM32G4");
    Suite::letters();
    Desk::serve();
}
