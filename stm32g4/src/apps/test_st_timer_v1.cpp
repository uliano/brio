// test_st_timer_v1 (stm32g4) - the suite of ST's general timer, versions 1,
// 2 and 3, on an STM32G4: version 2.
//
// The letters, what each judges and why no verdict depends on this chip are
// test/st/timer_v1_suite.hpp; the driver under test is brio/st/timer_v1.hpp
// through this family's table (brio/stm32g4/tim.hpp). This file states the
// timers' roles, the pads and the vectors; the clock, the counter and the
// console are the family's desk (test/st/desk_stm32g4.hpp). DMA1's channel 1
// plays the burst.
//
// THE WIRES, three jumpers, of two, three and four pads:
//
//   PB11 - PB4               TIM2 channel 4 to TIM3 channel 1
//   PB10 - PB14 - PB5        TIM2 channel 3 and TIM15 channel 1 to TIM3
//                            channel 2
//   PA1 - PA0 - PB3 - PA9    TIM2 channel 2 and TIM15 channel 1N to TIM3's
//                            ETR, TIM2 channel 1 and TIM15's break
//
// PB0, TIM3's third input, goes nowhere: letter r holds it low by a pull-down.
//
// Letters a, b, g, h, o, p, q, t and u need none; r needs the first two, for
// its second half. The pads are the data sheet's (DS12288 table 13). The
// console is the board's (boards/g474ce/board.hpp). On a board whose pads
// reach another one, that one is held in reset while the suite runs.
//
// build: boards = g474ce
// build: monitor_speed = 115200

#include <stdint.h>

#include "../../../test/st/desk_stm32g4.hpp"
#include "../../../test/st/timer_v1_suite.hpp"
#include "stm32g4/dma.hpp"
#include "stm32g4/tim.hpp"

namespace {

using namespace brio;

struct Desk : Stm32g4Desk {
    using Chip = Stm32g4Timer;

    static constexpr uint8_t source = 2;
    static constexpr uint8_t meter = 3;
    static constexpr uint8_t counter = 3;
    static constexpr uint8_t pair = 15;
    static constexpr uint8_t advanced = 1;
    static constexpr uint8_t basic = 6;
    static constexpr uint8_t twin_a = 1;    // its update
    static constexpr uint8_t twin_b = 16;    // every flag it has
    static constexpr uint8_t watcher = 4;
    static constexpr uint8_t ruler = 0;

    static constexpr uint8_t wave = 3;
    static constexpr uint8_t gate = 1;
    static constexpr PinSel source_wave{'B', 11, PinFunction::af1};
    static constexpr PinSel source_wave2{'B', 10, PinFunction::af1};
    static constexpr PinSel source_gate{'A', 1, PinFunction::af1};
    static constexpr PinSel source_1{'A', 0, PinFunction::af1};
    static constexpr PinSel meter_1{'B', 4, PinFunction::af2};
    static constexpr PinSel meter_2{'B', 5, PinFunction::af2};
    static constexpr PinSel meter_3{'B', 0, PinFunction::af2};
    static constexpr PinSel counter_1{'B', 4, PinFunction::af2};
    static constexpr PinSel counter_2{'B', 5, PinFunction::af2};
    static constexpr PinSel counter_etr{'B', 3, PinFunction::af10};
    static constexpr PinSel pair_out{'B', 14, PinFunction::af1};
    static constexpr PinSel pair_out_n{'A', 1, PinFunction::af9};
    static constexpr PinSel pair_break{'A', 9, PinFunction::af9};
    static constexpr PinSel break_drive{'A', 1};
    static constexpr PinSpeed speed = PinSpeed::high;

    /// No timer of this family reads another's channel inside the chip.
    static constexpr uint8_t inner_reader = 0;
    static constexpr uint8_t inner_code = 0;
    static constexpr uint8_t inner_source = 0;
    static constexpr PinSel inner_pad = source_1;

    using Burst = DmaTxEngine<1, 1, uint16_t>;
    static constexpr uint8_t burst_request = Tim<meter>::dma_update_request();
    static constexpr bool may_write_reserved = true;

    static constexpr TimTrigger link(uint8_t slave, uint8_t master) {
        return static_cast<TimTrigger>(tim_trigger_index_for(slave, master));
    }
    static constexpr uint32_t timer_hz(uint8_t) { return Clock::hz; }
};
static_assert(tim_trigger_index_for(Desk::meter, Desk::source) != 0xFFu &&
              tim_trigger_index_for(Desk::meter, Desk::advanced) != 0xFFu &&
              tim_trigger_index_for(Desk::advanced, Desk::source) != 0xFFu &&
              tim_trigger_index_for(Desk::source, Desk::meter) != 0xFFu &&
              tim_trigger_index_for(Desk::watcher, Desk::counter) != 0xFFu);

using Suite = TimerV1Suite<Desk>;

} // namespace

extern "C" void TIM2_IRQHandler() { Suite::isr(TIM2_IRQn); }
extern "C" void TIM1_UP_TIM16_IRQHandler() { Suite::isr(TIM1_UP_TIM16_IRQn); }
extern "C" void TIM1_CC_IRQHandler() { Suite::isr(TIM1_CC_IRQn); }
extern "C" void TIM1_TRG_COM_TIM17_IRQHandler() { Suite::isr(TIM1_TRG_COM_TIM17_IRQn); }
extern "C" void TIM1_BRK_TIM15_IRQHandler() { Suite::isr(TIM1_BRK_TIM15_IRQn); }
extern "C" void TIM6_DAC_IRQHandler() { Suite::isr(TIM6_DAC_IRQn); }
extern "C" void DMA1_Channel1_IRQHandler() { Suite::dma_isr(); }
extern "C" void USART2_IRQHandler() { (void)Desk::Console::isr(); }
extern "C" void SysTick_Handler() { brio::Ticker::tick(); }

int main() {
    Desk::begin("test_st_timer_v1 - ST's timer, versions 1 to 3, on an STM32G4");
    Suite::letters();
    Desk::serve();
}
